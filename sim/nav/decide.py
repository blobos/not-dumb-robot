"""Ask Laya what the robot should do next: typed state in, action label out.

Laya is not a chat model. It is a non-autoregressive typed-decision engine:
you hand it a state string and a dict of typed questions, and it returns a
label with calibrated probabilities, a conformal prediction set, an abstain
flag and a route (``auto`` / ``review``). Nothing is generated, so nothing can
come back except a label this module offered it.

That shapes the whole integration:

    typed sentence  ->  Laya choice question  ->  one label + slots  ->  executor

``actions.py`` owns the labels; this module owns the call and the reading of
the answer. The two are separate so the vocabulary is testable with no
weights and no GPU, and the Laya-specific code has one file to change if the
answer shape moves.

**Which checkpoint.** ``laya.load("convaiinnovations/laya")`` is the English
encoder, the default since 0.6.0: on short English decisions it was about as
accurate as the vega engine and 5-10x faster on CPU, and this vocabulary is 8
short English labels. ``--vega`` switches to ``Agent(vegaml=True)`` for the
long-context / media path, at roughly 10x the latency.

**Why ``route`` and not a confidence number.** The docs are explicit: "Gate on
route, never on a confidence number." So a decision is only executed when
Laya says ``auto``; ``review`` (it abstained, or its conformal set holds more
than one option) becomes a question to the user carrying the set it was
unsure between. That is the honest failure: the robot asks instead of
guessing.

Sources:
- question schema + answer keys: https://nandhakishorm.github.io/laya/reference/agent/
- route / abstain / prediction_set semantics: https://pypi.org/project/laya/
"""

import argparse
import json
import os
import sys
import time
import warnings

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import actions  # noqa: E402

# The checkpoint this vocabulary is written for. See the module docstring.
ENGLISH = 'convaiinnovations/laya'

# Confidence below which a route="auto" answer is worth asking about anyway.
# Laya's own abstain threshold is the primary gate; this is a second,
# conservative one so a badly-calibrated case cannot drive the robot on a coin
# flip. Deliberately low: it should almost never fire, and when it does,
# asking is the right outcome.
MIN_CONFIDENCE = 0.5


def load_agent(vega=False, device=None, model=ENGLISH):
    """Load a Laya agent. ``laya`` is imported here so the rest is free.

    Importing ``laya`` pulls in torch, which costs seconds and ~1.5 GB; a
    caller that only wants the question dicts should not pay that.
    """
    import laya
    if vega:
        return laya.load(vegaml=True, device=device)
    return laya.load(model, device=device)


def typed_sentence(state, utterance=None):
    """The string Laya reads: the request, then what the camera saw.

    Laya decides over text, so the state has to be flattened. Order matters
    for an engine reading one pass: first what was asked, then what is true
    now. See ``_render`` for how the state is flattened -- in short, the
    state's ``summary`` (the sentence ``state.build()`` writes for Laya),
    which keeps the text independent of whether cv2 is installed.
    """
    parts = []
    if utterance:
        parts.append('The user said: %s' % utterance.strip())
    if state:
        parts.append('The robot currently sees:\n%s' % _render(state))
    if not parts:
        parts.append('The robot has no state and no request yet.')
    return '\n\n'.join(parts)


def _render(state):
    """Prose for a state dict, tolerating a caller that passes a string.

    Preference order, deliberately import-independent:

    1. ``summary`` -- the one sentence ``state.build()`` produces for
       exactly this (see ``state._summary``). Every real scan carries one,
       and hand-built or CLI states supply one too, so preferring it means
       the text Laya reads does not change with whether the ``state``
       module happens to be importable. (The old code preferred
       ``state.prompt()`` and used ``summary`` only when the import
       raised, so installing cv2 silently changed -- and degraded --
       what Laya read.)
    2. ``state.prompt(state)`` -- for a dict shaped like ``build()``
       output (an ``objects`` list) but with no summary.
    3. ``json.dumps(state)`` -- anything else, so a minimal dict still
       reaches the model as text.

    Only the import in (2) is tolerated to fail (``ImportError`` -- e.g.
    no cv2 stack). A genuine render error propagates: silently falling
    back would hide a malformed state behind different prose.
    """
    if isinstance(state, str):
        return state
    summary = state.get('summary')
    if summary:
        return summary
    if isinstance(state.get('objects'), list):
        try:
            import state as world_state
        except ImportError:
            return json.dumps(state)
        return world_state.prompt(state)
    return json.dumps(state)


def _answer(result, qid):
    """The answer dict for ``qid``, or ``None`` when the model skipped it."""
    return (result.get('answers') or {}).get(qid)


def _predict(agent, text, questions):
    """``agent.predict`` with the confidence gate on, whatever the model is.

    ``min_confidence`` is the documented abstention mechanism for the classic
    encoder: it stamps ``abstention`` onto every answer. The vega path ignores
    the argument (it routes on its conformal set instead), so it is safe to
    pass to both and lets one code path serve either checkpoint.
    """
    try:
        result = agent.predict(text, questions, min_confidence=MIN_CONFIDENCE)
    except TypeError:
        # A checkpoint whose predict() predates the parameter; fall back to
        # the bare call and let _accepted() apply the threshold itself.
        result = agent.predict(text, questions)
    _check_option_budget(result)
    return result


def _check_option_budget(result):
    """Warn when the head budget collapsed two options onto one token span.

    Laya reports this in ``usage["options"]`` and only when it happened: an
    answer chosen among 42 distinguishable spans of 58 has a ceiling that is
    the budget's and not the model's. For a fixed action vocabulary that is a
    silent bug - an action becomes unreachable - so it is surfaced rather than
    left for someone to notice the robot never picks ``drop``.
    """
    usage = (result or {}).get('usage') or {}
    stats = usage.get('options')
    if not stats:
        return
    total, distinct = stats.get('total'), stats.get('options_distinct')
    if total is not None and distinct is not None and distinct < total:
        warnings.warn(
            'Laya collapsed %d of %d options onto shared token spans '
            '(tokens_per_option=%s); shorten the descriptions in actions.py '
            'or raise head_max_len'
            % (total - distinct, total, stats.get('tokens_per_option')),
            RuntimeWarning)


def _accepted(answer):
    """True when Laya is confident enough for the robot to act on the label.

    Two checkpoints answer with different surface shapes, so this reads both
    rather than assuming one:

    * the classic encoder (default) has no ``route``/``prediction_set`` at all.
      Its abstention mechanism is the ``min_confidence`` gate we pass to
      ``predict``, which stamps ``abstention`` (``passed``/``abstained``/
      ``unevaluated``) onto each answer. Anything but ``passed`` is a refusal.
    * vegaml (``--vega``) adds ``route`` (``auto``/``review``), ``abstain`` and
      ``prediction_set``. The documented rule is to gate on ``route``, and a
      conformal set with two or more options means the input really is
      ambiguous even when the top probability is high.

    ``answer_confidence`` is the calibrated number in both cases. ``confidence``
    is normalized entropy and is explicitly not calibrated, so it is ignored
    here even though it is present.
    """
    if not answer:
        return False
    abstention = answer.get('abstention')
    if abstention is not None and abstention != 'passed':
        return False
    if answer.get('abstain'):
        return False
    if answer.get('route') not in (None, 'auto'):
        return False
    pset = answer.get('prediction_set')
    if pset is not None and len(pset) > 1:
        return False
    conf = answer.get('answer_confidence')
    if conf is not None and conf < MIN_CONFIDENCE:
        return False
    return True


def decide(agent, state, utterance=None, candidate_labels=(),
           questions=None):
    """Choose the next action, and its slots, for one state.

    Returns a plain dict - ``action``, ``slots``, ``accepted``, ``route``,
    ``confidence``, ``prediction_set``, ``answer`` - so the caller (a ROS
    node, a CLI, a test) never touches Laya's object graph. ``accepted`` is
    the only field the executor should branch on.

    Two forward passes at most: one for the action, one for its slots. Slot
    questions are only asked once the action is accepted, because a slot for a
    decision we are not going to execute is wasted work and invites acting on
    a guess.
    """
    questions = questions or actions.questions(candidate_labels)
    text = typed_sentence(state, utterance)
    started = time.time()
    result = _predict(agent, text, questions)
    action_answer = _answer(result, 'action')

    out = dict(
        text=text,
        action=None,
        slots={},
        accepted=False,
        route=(action_answer or {}).get('route'),
        confidence=(action_answer or {}).get('answer_confidence'),
        prediction_set=(action_answer or {}).get('prediction_set'),
        answer=action_answer,
        latency=round(time.time() - started, 3),
        questions=questions,
    )
    if not action_answer:
        out['reason'] = 'Laya returned no answer for the action question'
        return out

    action = action_answer.get('choice')
    if action not in actions.ACTIONS:
        # An out-of-vocabulary label is a bug in the question dict, not a
        # decision. Say so rather than handing it to the executor.
        out['reason'] = 'answer %r is not in the vocabulary' % (action,)
        return out
    out['action'] = action

    if not _accepted(action_answer):
        out['reason'] = _why_not(action_answer)
        # Nothing is executed. The caller turns this into a question for the
        # user; we do not invent a route the engine may not have reported.
        return out

    slots = actions.slot_questions(action, candidate_labels)
    if slots:
        slot_result = _predict(agent, text, slots)
        detail = {}
        for name in slots:
            ans = _answer(slot_result, name)
            if ans and ans.get('choice') is not None:
                out['slots'][name] = ans['choice']
                detail[name] = dict(
                    confidence=ans.get('answer_confidence'),
                    route=ans.get('route'),
                    accepted=_accepted(ans),
                )
        if detail:
            out['slots_detail'] = detail

    # An action that is in the vocabulary but has no executor must not be
    # reported as ready to run: the robot can only say it cannot do that.
    if not actions.available(action):
        out['reason'] = '%s is in the vocabulary, but %s' % (
            action, actions.CAPABILITY[actions.ACTIONS[action]['capability']])
        return out

    # A room action with no room is not executable; treat it as a question to
    # the user rather than driving somewhere arbitrary.
    if 'room' in actions.ACTIONS[action]['args'] \
            and not out['slots'].get('room'):
        out['reason'] = 'no room was chosen for %s' % action
        return out

    out['accepted'] = True
    out['command'] = actions.to_command(action, out['slots'])
    return out


def _why_not(answer):
    """One clause naming why the answer was not acted on."""
    if answer.get('abstention') == 'abstained':
        return 'Laya abstained (answer_confidence %.2f below %.2f)' % (
            answer.get('answer_confidence') or 0.0, MIN_CONFIDENCE)
    if answer.get('abstention') == 'unevaluated':
        return 'Laya could not score this answer'
    if answer.get('abstain'):
        return 'Laya abstained'
    pset = answer.get('prediction_set') or []
    if len(pset) > 1:
        return 'ambiguous: %s' % ' or '.join(pset)
    conf = answer.get('answer_confidence')
    if conf is not None and conf < MIN_CONFIDENCE:
        return 'confidence %.2f below %.2f' % (conf, MIN_CONFIDENCE)
    return 'route=%s' % (answer.get('route'),)


def render(decision):
    """Human-readable summary of a decision, for the CLI and node logs."""
    lines = ['action   %s  (route %s, confidence %s)'
             % (decision.get('action') or 'none', decision.get('route'),
                _fmt(decision.get('confidence')))]
    if decision.get('slots'):
        lines.append('slots    %s' % ', '.join(
            '%s=%s' % (k, v) for k, v in decision['slots'].items()))
    lines.append('accepted %s' % ('yes' if decision.get('accepted') else 'no'))
    if decision.get('command'):
        lines.append('command  room_nav %r' % decision['command'])
    if decision.get('reason'):
        lines.append('reason   %s' % decision['reason'])
    if decision.get('latency') is not None:
        lines.append('latency  %.3fs' % decision['latency'])
    return '\n'.join(lines)


def _fmt(v):
    return 'n/a' if v is None else ('%.2f' % v)


def _main(argv):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('utterance', nargs='*',
                    help='what the user asked, e.g. "what is cooking?"')
    ap.add_argument('--state', help='state_*.json written by room_nav.py')
    ap.add_argument('--room', help='room, when no --state file is given')
    ap.add_argument('--objects', nargs='*', default=None,
                    help='object labels the camera saw')
    ap.add_argument('--vega', action='store_true',
                    help='use the vegaml engine instead of the English encoder')
    ap.add_argument('--device', help='cpu, cuda, mps (default: auto)')
    ap.add_argument('--model', default=ENGLISH, help='checkpoint id or alias')
    ap.add_argument('--questions', action='store_true',
                    help='print the question dict and exit, no model load')
    ap.add_argument('--json', action='store_true', help='emit the decision dict')
    args = ap.parse_args(argv)

    utterance = ' '.join(args.utterance) or None

    if args.questions:
        print(json.dumps(actions.questions(args.objects or ()), indent=2))
        return 0

    state = None
    if args.state:
        with open(args.state) as f:
            state = json.load(f)
    elif args.room or args.objects:
        # A minimal state, so the CLI is usable without a scan on disk. The
        # shape matches state.build() closely enough that prompt() renders it.
        state = dict(room=args.room, objects=[], object_count=0,
                     labels=sorted(args.objects or ()), missing=[],
                     expected=None, source=None,
                     summary='in %s' % (args.room or 'view'))

    labels = (state or {}).get('labels') or args.objects or ()
    agent = load_agent(vega=args.vega, device=args.device, model=args.model)
    decision = decide(agent, state, utterance, candidate_labels=labels)
    if args.json:
        out = {k: v for k, v in decision.items() if k != 'questions'}
        print(json.dumps(out, indent=2, default=str))
    else:
        print(render(decision))
    return 0 if decision['accepted'] else 1


if __name__ == '__main__':
    sys.exit(_main(sys.argv[1:]))