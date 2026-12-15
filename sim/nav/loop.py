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
fresh, and ``reply()`` says so plainly.

``reply()`` is deterministic template prose over the state's own
``summary``/``missing`` fields (``state.py`` produces them for exactly
this). The generative version - Qwen, per the proposal - is deliberately
left out: ``_generate()`` is the single seam, returns None today, and
swapping Qwen in later is a one-function change in which nothing else
moves. No generative model is imported here.

Boundaries stay separate: ``resolve`` and ``execute`` are injected so each
is testable alone (``test_loop.py`` needs no sim, no checkpoint). Importing
this module loads neither laya/torch nor ROS; the real executor is
imported lazily, only when a step executes something.
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import resolve as resolver  # noqa: E402

__all__ = ['step', 'reply']

# Intents that carry something to execute. Everything else (report, chat,
# stop, ask_clarification) ends the turn where it is: no driving, and the
# prior state - if any - is what reply() describes.
_EXECUTABLE = frozenset({'inspect', 'navigate'})


def _generate(prompt):
    """Qwen hook: turn a state prompt into prose. Not implemented yet.

    Deliberately returns None: reply() falls back to its deterministic
    template sentence whenever this returns None. When Qwen lands, this one
    function is the only thing that changes - call the local model, return
    its sentence, and reply()/step() keep working untouched. Until then no
    generative model is involved anywhere in the loop.
    """
    return None


def _fresh_state(resolved, executor, prior_state):
    """(state, executed_flag) for one resolved action.

    ``executor`` is execute.run by default (resolved -> state|None) or any
    callable with that shape in tests. A non-executable or unsupported
    intent never calls it and keeps the prior state.
    """
    if resolved.get('unsupported') or resolved.get('intent') not in _EXECUTABLE:
        return prior_state, False
    return executor(resolved), True


def _decide_next(resolved, fresh, executed):
    """The loop's decision for the following turn, from what came back."""
    if executed and fresh is None:
        return 'error'  # asked the robot, got silence: report, don't invent
    if resolved.get('route') == 'review' or \
            resolved.get('intent') == 'ask_clarification':
        return 'ask_clarification'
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
    return dict(
        intent=resolved.get('intent'),
        args=resolved.get('args') or {},
        confidence=resolved.get('confidence'),
        margin=resolved.get('margin'),
        route=resolved.get('route'),
        command=resolved.get('command'),
        unsupported=bool(resolved.get('unsupported')),
        reason=resolved.get('reason'),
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


def reply(result):
    """One sentence of plain English for the user, from a step() result.

    Deterministic templates over the state's own fields - never generated
    text (``_generate``, the Qwen hook, is consulted first and returns None
    today, so the template below is what actually runs). A failed step
    (``next == 'error'`` or a None state after execution) says so plainly
    and borrows no summary from an earlier turn.
    """
    state = result.get('state')
    prompt = _summary_of(state) or 'no state'
    generated = _generate('Say, in one sentence, what the robot sees: %s'
                          % prompt)
    if generated:
        return generated

    if result.get('next') == 'error' or \
            (result.get('executed') and state is None):
        return ('I could not get a fresh look from the robot, so I cannot '
                'tell what is there right now.')

    if result.get('unsupported'):
        target = (result.get('args') or {}).get('object') or 'that'
        return ("I cannot pick up the %s yet - there is no executor for "
                'pickup in this stack.' % target)

    summary = _summary_of(state)
    missing = list((state or {}).get('missing') or [])
    room = _room_of(state)

    if result.get('next') == 'ask_clarification':
        labels = _labels_of(state) or \
            [c.get('intent') for c in result.get('candidates') or []
             if c.get('intent')]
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


def _main(argv):
    """CLI behind ./sim/ask.sh: one utterance, or a REPL with no argument."""
    import argparse
    import json
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('utterance', nargs='*', help='what to say, quoted')
    ap.add_argument('--json', action='store_true',
                    help='also print the step() result as JSON')
    args = ap.parse_args(argv)

    state = None
    if args.utterance:
        result = step(' '.join(args.utterance), state=state)
        print(reply(result))
        if args.json:
            print(json.dumps(result, indent=2, default=str))
        return 1 if result.get('next') == 'error' else 0

    print("Ask the robot something (blank line or Ctrl-D to quit).")
    while True:
        try:
            line = input('you> ')
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if not line.strip():
            break
        result = step(line, state=state)
        state = result.get('state')
        print(reply(result))
        if args.json:
            print(json.dumps(result, indent=2, default=str))
    return 0


if __name__ == '__main__':
    sys.exit(_main(sys.argv[1:]))
