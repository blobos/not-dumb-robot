"""The closed loop: a sentence in, the robot acts, fresh state back, reply.

    User -> Laya -> robot_action -> Robot -> CV -> updated state -> Laya
                                                               \\-> Qwen (prose)

``step()`` is one turn of that loop: ``resolve.resolve()`` (Laya picks an
intent), then ``execute.run()`` (robot acts, CV returns the new state),
then a ``next`` decision from what actually came back: 'error' (asked,
got silence), 'inspect' (expected objects unseen; look again),
'ask_clarification' (review route, or several candidates), 'done'.

A step whose fresh state is None is a failure to report, never a success:
``next`` is 'error', the prior state is dropped rather than re-sold as
fresh, and ``reply()`` says so plainly - with the executor's reason when
``step()`` carries one (``result['reason']``: 'sim not running ...', a
scan timeout, ...), so a dead sim does not read as a vision failure.

A question about the robot's own location ('where are you', 'where am I')
is not a look and not a drive: ``resolve`` short-circuits it to a terminal
``report`` marked ``args['task'] = 'self_location'``, and ``reply()``
answers from the state's ``room`` alone (the waypoint of the last scan -
``state.py`` has no pose) or says it has no position to report.

``reply()`` asks ``_generate()`` for prose first - Qwen, per the
proposal, via ``llm.py`` - and falls back to deterministic template prose
over the state's own ``summary``/``missing`` fields (``state.py`` produces
them for exactly this) whenever ``_generate()`` returns None: lane
disabled, ollama unreachable, model error, or timeout. That fallback is
not vestigial; it is what keeps a turn alive when the prose lane is down.

Two honesty invariants stay in ``reply()``, never delegated to the model
(measured on ``qwen3:1.7b`` against the committed kitchen fixture: given
the full summary it either parrots the fragment or replies 'The robot
sees a cup, a fork, an apple, and a plate...' - silently presenting the
missing fork as seen and collapsing every ``cup or fork or plate``
ambiguity to a definite):

* ``llm.py`` owns the one instruction prefix. ``reply()`` hands
  ``_generate()`` bare state text; pre-wrapping it here (the old code)
  double-prefixed the prompt and made the model echo the fragment.
* The ``missing`` caveat is appended by ``reply()`` itself, over prose
  generated from the seen-only fragment, with any caveat the model
  worded anyway stripped first - so the absence is communicated exactly
  once and a missing item is never presented as present.

Boundaries stay separate: ``resolve`` and ``execute`` are injected so each
is testable alone (``test_loop.py`` needs no sim, no checkpoint). Importing
this module loads neither laya/torch nor ROS; the real executor is
imported lazily, only when a step executes something.

Audio lanes (``stt.py``/``tts.py``, both stdlib-only clients that
subprocess into ``.venv-audio``/``.venv-tts`` - see those modules for
the boundary decision): speech in is opt-in (``--voice``/``--wav`` in
``_main``) and gated - the transcript is shown, empty/garbage is
re-asked rather than executed, and anything heard needs a "yes" before
it reaches ``step()`` (typed input is trusted as before). Speech out
(``--speak``/``ROBOT_TTS=1``) voices whatever ``reply()`` returned and
fails soft to the printed sentence. Neither lane decides anything:
STT produces text for Laya, TTS only reads finished prose.
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import resolve as resolver  # noqa: E402

__all__ = ['step', 'reply']

# Intents that carry something to execute. Everything else (report, chat,
# stop, ask_clarification) ends the turn where it is: no driving, and the
# prior state - if any - is what reply() describes. pickup/drop execute via
# grasp.py (execute.run parses the verdict; a failed grasp is an error).
_EXECUTABLE = frozenset({'inspect', 'navigate', 'pickup', 'drop'})


def _generate(prompt):
    """Qwen hook: turn a state prompt into prose (``llm.generate_sentence``).

    Returns one grounded sentence, or None whenever the prose lane is
    unavailable for any reason (disabled, unreachable, timed out, model
    error) - see ``llm.py``. reply() falls back to its deterministic
    template on None. This function only ever words what the state says;
    it cannot choose an action (that is Laya, in ``resolve``).
    """
    import llm
    return llm.generate_sentence(prompt)


def _fresh_state(resolved, executor, prior_state):
    """(state, executed_flag) for one resolved action.

    ``executor`` is execute.run by default (resolved -> state|None) or any
    callable with that shape in tests. A non-executable or unsupported
    intent never calls it and keeps the prior state. A grasp/drop run
    writes no new scan file and returns ``{'grasp': ...}`` alone; fold it
    onto ``prior_state`` so a follow-up ``drop`` still has ``labels``.
    """
    if resolved.get('unsupported') or resolved.get('intent') not in _EXECUTABLE:
        return prior_state, False
    fresh = executor(resolved)
    if (isinstance(fresh, dict) and set(fresh) == {'grasp'}
            and isinstance(prior_state, dict)):
        fresh = dict(prior_state, grasp=fresh['grasp'])
    return fresh, True


def _decide_next(resolved, fresh, executed):
    """The loop's decision for the following turn, from what came back."""
    if executed and fresh is None:
        return 'error'  # asked the robot, got silence: report, don't invent
    if resolved.get('route') == 'review' or \
            resolved.get('intent') == 'ask_clarification':
        return 'ask_clarification'
    if (resolved.get('args') or {}).get('task') == 'self_location':
        # Answered from the prior state's room; nothing to look at or ask
        # about, and the prior state's missing tail is not this turn's.
        return 'done'
    state = fresh if isinstance(fresh, dict) else {}
    if state.get('missing'):
        # Expected but unseen: nothing seen at all -> look again; something
        # seen -> the user chooses among candidates (and hears the miss).
        return 'inspect' if not state.get('objects') else 'ask_clarification'
    if executed and len(state.get('objects') or ()) > 1 and \
            resolved.get('intent') in ('inspect', 'navigate'):
        # Several things in view: name them and ask, don't guess.
        return 'ask_clarification'
    return 'done'



def step(utterance, state=None, agent=None, executor=None):
    """One closed-loop turn: resolve, execute, decide what is next.

    ``state`` is the prior ``state.py`` dict (or None on the first turn);
    ``agent`` is an injected Laya agent (default: resolve's lazy one);
    ``executor`` is an injected ``execute.run``-shaped callable (default:
    the real one, imported lazily so tests stay sim-free).

    Returns a dict carrying the resolved ``intent``, ``args``, ``confidence``,
    ``margin``, the request ``command`` token, ``route``/``unsupported``/
    ``reason``, the new ``state`` (fresh from the robot when executed, the
    prior state when nothing executed, or None on failure), and ``next``.
    """
    resolved = resolver.resolve(utterance, state=state, agent=agent)
    if executor is None and resolved.get('intent') in _EXECUTABLE \
            and not resolved.get('unsupported') and resolved.get('command'):
        import execute
        executor = execute.run
    fresh, executed = state, False
    if executor is not None:
        fresh, executed = _fresh_state(resolved, executor, state)
    nxt = _decide_next(resolved, fresh, executed)
    if executed and fresh is None:
        fresh = None  # failure: never re-sell the prior state as fresh
    reason = resolved.get('reason')
    if reason is None and executed and fresh is None:
        reason = getattr(executor, 'last_error', None)
    return dict(
        intent=resolved.get('intent'),
        args=resolved.get('args') or {},
        confidence=resolved.get('confidence'),
        margin=resolved.get('margin'),
        route=resolved.get('route'),
        command=resolved.get('command'),
        unsupported=bool(resolved.get('unsupported')),
        reason=reason,
        candidates=resolved.get('candidates') or [],
        state=fresh,
        next=nxt,
        executed=executed,
        utterance=utterance,
    )


def _summary_of(state):
    return (state or {}).get('summary') or ''


def _room_of(state):
    return (state or {}).get('room')


def _labels_of(state):
    labels = []
    for obj in (state or {}).get('objects') or []:
        label = obj.get('label') if isinstance(obj, dict) else None
        if label and label not in labels:
            labels.append(label)
    if labels:
        return labels
    return list((state or {}).get('labels') or [])


def _join(names):
    if len(names) <= 1:
        return ''.join(names)
    return ', '.join(names[:-1]) + ' and ' + names[-1]


def _seen_summary(state):
    """The state's summary with its ``not seen though expected`` tail cut.

    The tail is ``state.py``'s rendering of ``missing``; ``reply()``
    re-appends that information deterministically (see
    ``_with_missing_caveat``), so the model is only ever asked to word
    what *was* seen - the one job a 1.7b does reliably.
    """
    return _summary_of(state).split('; not seen though expected')[0].strip()


def _strip_model_caveat(generated, missing):
    """Cut any caveat clause the model worded itself, at the first marker.

    ``reply()`` owns the canonical caveat; a model-worded one (raw fragment
    echo, or 'but X was not seen') would otherwise double it. Cuts at the
    first of the known markers and trims the dangling separator/period.
    """
    text = generated
    cut = len(text)
    for marker in ('; not seen though expected', 'not seen though expected',
                   'was not seen', 'were not seen'):
        idx = text.lower().find(marker)
        if idx != -1:
            cut = min(cut, idx)
    if cut < len(text):
        text = text[:cut].rstrip(' ;,.')
        # '…, but fork was not seen' cut at 'was not seen' leaves the
        # dangling '…, but fork' subject fragment: drop it too, else the
        # appended caveat doubles the item ('but fork, but fork was...').
        lowered = text.lower()
        for lead in (', but ', '; but ', ' but '):
            idx = lowered.rfind(lead)
            if idx != -1 and ' ' not in text[idx + len(lead):].strip():
                text = text[:idx].rstrip(' ;,.')
                break
    return text


def _with_missing_caveat(generated, missing):
    """``generated`` prose + the one deterministic ``missing`` caveat.

    No ``missing`` -> prose unchanged. Otherwise any caveat the model
    added is stripped and ``but <items> was not seen though expected``
    is appended exactly once, so the absence survives into the sentence
    in readable form and a missing item is never presented as present
    by the caveat itself.
    """
    if not missing:
        return generated
    body = _strip_model_caveat(generated, missing).rstrip('.!?').strip()
    return '%s, but %s was not seen though expected.' % (body, _join(missing))


def reply(result):
    """One sentence of plain English for the user, from a step() result.

    Prose from ``_generate`` (Qwen via ``llm.py``) when the lane answers,
    else the deterministic templates over the state's own fields below.
    ``llm.py`` owns the one instruction prefix, so ``_generate()`` gets
    bare state text (the seen-only summary); the ``missing`` caveat is
    appended deterministically via ``_with_missing_caveat`` - never left
    to the model, which measuredly drops it or presents the missing item
    as seen. A failed step
    (``next == 'error'`` or a None state after execution) says so plainly,
    borrows no summary from an earlier turn, and names the executor's
    reason when the step carries one (``result['reason']``) - so a dead sim
    reads as 'sim not running ...' and not as a vision failure. No reason
    -> the sentence is the bare one, with no invented cause.

    A self-location turn (``args['task'] == 'self_location'``, set by
    ``resolve._is_self_location``) is answered from the state's own
    ``room`` - the waypoint the last scan was taken at - and says plainly
    that the robot has no pose to report; it never claims a fresh look.
    """
    state = result.get('state')
    if result.get('next') == 'error' or \
            (result.get('executed') and state is None):
        # A failed grasp/drop is an error too, but it must be reported as
        # THAT (object + reason), never silently as a fresh-look failure
        # and never as a success. Checked before the generic branch.
        if result.get('intent') in ('pickup', 'drop') and result.get('executed'):
            target = (result.get('args') or {}).get('object') or 'that'
            verb = 'pick up' if result.get('intent') == 'pickup' else 'drop'
            reason = result.get('reason') or ''
            detail = (' (%s)' % reason) if reason else ''
            return ('I tried to %s the %s but the grasp failed%s.'
                    % (verb, target, detail))
        # A failed look is reported as the executor saw it. ``step()`` puts
        # the reason in ``result['reason']`` (execute.run's ``last_error``:
        # 'sim not running ...', a scan timeout, ...); dropping it made a
        # dead sim look like a vision failure. No reason -> no invented
        # cause, the sentence stays exactly as before.
        reason = result.get('reason') or ''
        detail = (' (%s)' % reason) if reason else ''
        return ('I could not get a fresh look from the robot%s, so I cannot '
                'tell what is there right now.' % detail)

    if result.get('unsupported'):
        # Genuinely no executor in this stack (capability 'none'). pickup/
        # drop are NOT here any more - they execute, and a failed grasp
        # comes back as next='error' above, never as this sentence.
        target = (result.get('args') or {}).get('object') or 'that'
        return ("I cannot pick up the %s - this stack has no executor for "
                'pickup.' % target)

    # Verified grasp/drop: say what was actually held/released, and how.
    grasp = (state or {}).get('grasp') if isinstance(state, dict) else None
    if result.get('intent') in ('pickup', 'drop') and grasp and grasp.get('ok'):
        held = grasp.get('held') or (result.get('args') or {}).get('object') or 'it'
        method = grasp.get('method')
        if result.get('intent') == 'pickup':
            how = ' (held by friction)' if method == 'friction' else \
                ' (held by attach lock)' if method == 'attach' else ''
            return 'I picked up the %s%s.' % (held, how)
        return 'I dropped the %s.' % held
    if result.get('intent') in ('pickup', 'drop') and result.get('executed'):
        # Executed but no verified grasp stamped: a failed grasp. Say so,
        # with the executor's reason when the step carries one - never a
        # silent "picked up" (the forbidden outcome of the grasp card).
        target = (result.get('args') or {}).get('object') or 'that'
        verb = 'pick up' if result.get('intent') == 'pickup' else 'drop'
        reason = result.get('reason') or ''
        detail = (' (%s)' % reason) if reason else ''
        return 'I tried to %s the %s but the grasp failed%s.' % (
            verb, target, detail)

    if result.get('intent') == 'stop':
        return 'Stopping.'
    if result.get('intent') == 'chat':
        return 'Hello - ready for a command.'

    if (result.get('args') or {}).get('task') == 'self_location':
        # 'where are you' is not a look and not a drive: ``resolve`` stops a
        # self-location question before the model (``_is_self_location``).
        # The state has no pose - ``room`` is only the waypoint the last
        # scan was taken at - so the only honest answer is that room (as
        # the last known location) or a plain statement that there is no
        # position to report. Never rendered from a summary as if the robot
        # had just looked.
        room = _room_of(state)
        if room:
            return ('The last scan was taken in the %s, so that is the last '
                    'place I know of - but I cannot report my own position: '
                    'there is no pose in my state.' % room)
        return ('I cannot report my own position - there is no pose in my '
                'state, and no scan has been taken yet for a last known '
                'room.')

    # Bare state text only: llm.py owns the single instruction prefix.
    # The seen-only summary (no `missing` tail) is what gets worded; the
    # caveat is appended deterministically below. Never hand 'no state'
    # to Qwen when state is absent - let the clarification/template branch
    # answer honestly.
    seen = _seen_summary(state)
    if seen:
        generated = _generate(seen)
        if generated:
            missing = list((state or {}).get('missing') or [])
            return _with_missing_caveat(generated, missing)

    summary = _summary_of(state)
    missing = list((state or {}).get('missing') or [])
    room = _room_of(state)

    if result.get('next') == 'ask_clarification':
        # Only the state's own labels are objects. ``result['candidates']``
        # holds *intent* names from the resolver (the whole eight-action
        # distribution when the model abstains), so using it here worded
        # "I found ask_clarification, chat, inspect ... in view" on a turn
        # that never scanned anything. With no state the generic sentence
        # below is the honest one.
        labels = _labels_of(state)
        if labels and missing:
            return ('I found %s in %s, but %s was not seen though expected '
                    '- which one did you mean?' % (
                        _join(labels), ('the ' + room) if room else 'view',
                        _join(missing)))
        if labels:
            return ('I found %s in %s - which one did you mean?' % (
                _join(labels), ('the ' + room) if room else 'view'))
        if missing:
            return ('I looked in %s but %s was not seen though expected.' % (
                ('the ' + room) if room else 'view', _join(missing)))
        return 'I am not sure what you meant - could you say that again?'

    if result.get('next') == 'inspect':
        if missing:
            return ('I looked in %s but saw nothing, and %s was not seen '
                    'though expected.' % (
                        ('the ' + room) if room else 'view', _join(missing)))
        return 'I will look again.'

    if summary:
        sentence = summary[0].upper() + summary[1:]
        if not sentence.endswith('.'):
            sentence += '.'
        return sentence
    if result.get('intent') == 'stop':
        return 'Stopping.'
    return 'Done.'


def _speak_reply(text, force=False):
    """Voice ``text`` via tts.py when the lane is on; never raises.

    The sentence was already printed by the caller, so any failure
    (lane off, no voice/venv/player/device) is just a stderr line from
    tts.speak and the turn ends as it would without TTS. Imported
    lazily like execute/llm so importing loop loads no audio stack.
    """
    try:
        import tts
        return bool(tts.speak(text, force=force))
    except Exception:
        return False


def _prompt(prompt):
    """The confirm prompt, via builtins.input at call time (testable)."""
    return input(prompt)


def _confirm_transcript(transcript, input_fn=None, print_fn=print,
                        assume_yes=False):
    """Show + confirm a heard transcript before it may reach step().

    Returns the transcript to execute, or '' when it is unusable
    (empty/garbage - stt.is_usable) or the user says no. ``assume_yes``
    (--yes) skips only the prompt, never the usability gate: a garbage
    file transcript is refused even with --yes. The user may also edit
    on the spot: anything other than y/empty is treated as their
    corrected text (and re-gated), which is the cheapest recovery from
    a mishearing. Typed REPL input never passes through here.
    """
    import stt
    print_fn('you (heard): %s' % (transcript or '(nothing)'))
    if not stt.is_usable(transcript):
        print_fn('I could not make that out - nothing run. '
                 'Try --voice again, or type the command.')
        return ''
    if assume_yes:
        return transcript
    try:
        answer = (input_fn or _prompt)('run "%s"? [y/N] ' % transcript)
    except (EOFError, KeyboardInterrupt):
        print_fn()
        return ''
    answer = str(answer).strip()
    if answer.lower() in ('y', 'yes'):
        return transcript
    if answer and answer.lower() not in ('n', 'no'):
        # On-the-spot correction: trust it like typed input, but gate it.
        if stt.is_usable(answer):
            return answer
        print_fn('I could not make that out either - nothing run.')
        return ''
    print_fn('Okay, not running that.')
    return ''


def _run_turn(utterance, state, args, step_fn=None, input_fn=input,
              print_fn=print):
    """One CLI turn: print reply(), optionally speak it, honour --json.

    The sentence always prints first; TTS (when on) only voices what
    was printed, so a dead/absent audio lane can never hide a reply.
    Returns (result, exit_code). ``step_fn``/``input_fn``/``print_fn``
    are the test seams (``input_fn`` is unused here; kept for symmetry).
    """
    import json
    fn = step_fn or step
    result = fn(utterance, state=state)
    sentence = reply(result)
    print_fn(sentence)
    _speak_reply(sentence, force=args.speak)
    if args.json:
        print_fn(json.dumps(result, indent=2, default=str))
    code = 1 if result.get('next') == 'error' else 0
    return result, code


def _voice_utterance(args):
    """Text to execute from --voice/--wav, or '' (nothing may run).

    --voice records a clip and transcribes it (stt.listen: shown,
    re-asked on garbage, confirmed); --wav transcribes a file
    (stt.transcribe) then passes the same show/confirm gate
    (_confirm_transcript, --yes skips only the prompt). STTError is
    reported plainly here; the caller executes nothing on ''.
    """
    import stt
    try:
        if args.wav:
            transcript = stt.transcribe(args.wav)
            return _confirm_transcript(transcript, assume_yes=args.yes)
        # --voice: listen() owns show/re-ask/confirm (and always asks).
        return stt.listen(seconds=args.seconds)
    except stt.STTError as exc:
        print('error: %s - nothing run. Type the command instead.' % exc,
              file=sys.stderr)
        return ''


def _main(argv):
    """CLI behind ./sim/ask.sh: one utterance, or a REPL with no argument.

    Speech in is opt-in: ``--voice`` records one clip, ``--wav FILE``
    transcribes a recording; either way the transcript is shown and
    confirmed before it executes (``--yes`` skips the prompt for file
    runs). Speech out: ``--speak`` (or ROBOT_TTS=1) voices reply()'s
    sentence after printing it, failing soft to the printed text.
    Typed input (argument or REPL) is unchanged and unconfirmed.
    """
    import argparse
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('utterance', nargs='*', help='what to say, quoted')
    ap.add_argument('--json', action='store_true',
                    help='also print the step() result as JSON')
    ap.add_argument('--voice', action='store_true',
                    help='record one clip (arecord), transcribe, confirm, '
                         'then run it')
    ap.add_argument('--wav', metavar='FILE',
                    help='transcribe this WAV file instead of typing '
                         '(shown + confirmed; use --yes to skip the prompt)')
    ap.add_argument('--seconds', type=int, default=None,
                    help='--voice clip length in seconds '
                         '(default: ROBOT_STT_SECONDS or 5)')
    ap.add_argument('--yes', action='store_true',
                    help='with --wav: run a usable transcript without '
                         'asking (garbage is still refused)')
    ap.add_argument('--speak', action='store_true',
                    help='also speak the reply (needs ROBOT_TTS != 0; '
                         'fails soft to the printed sentence)')
    args = ap.parse_args(argv)
    if args.voice and args.wav:
        ap.error('--voice and --wav are alternatives, not both')
    if args.utterance and (args.voice or args.wav):
        ap.error('give the utterance OR --voice/--wav, not both')

    state = None
    if args.voice or args.wav:
        utterance = _voice_utterance(args)
        if not utterance:
            return 2  # heard nothing usable / user said no: run nothing
        _result, code = _run_turn(utterance, state, args)
        return code
    if args.utterance:
        _result, code = _run_turn(' '.join(args.utterance), state, args)
        return code

    print("Ask the robot something.")
    print("Leave with a blank line, Ctrl-D or Ctrl-C - any of them only ends this "
          "REPL.")
    while True:
        try:
            line = input('you> (blank line, Ctrl-D or Ctrl-C leaves) ')
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if not line.strip():
            break
        try:
            result, _code = _run_turn(line, state, args)
        except KeyboardInterrupt:
            # Ctrl-C in the middle of a turn. The robot leg is a `docker exec`
            # under a bounded `timeout -k` (execute.py), so it stops on its own;
            # the turn is dropped, not reported as done, and the prompt returns.
            print()
            print("Stopped that turn - nothing reported as done. Back at the "
                  "prompt.")
            continue
        state = result.get('state')
    return 0


if __name__ == '__main__':
    sys.exit(_main(sys.argv[1:]))
