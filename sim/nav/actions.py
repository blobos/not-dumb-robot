"""The robot's action vocabulary: the labels Laya is allowed to answer with.

This is the contract between the decision model and the robot. Laya does not
generate text - it picks one label from a fixed set of options (a ``choice``
question) and answers yes/no statements about the state (``noul``). So the
whole space of things the robot can decide to do has to be written down here,
as label + one-line description, and nothing outside this table can ever come
back from the model.

The eight actions are the proposal's own list (``Docs/Proposal.md``), not an
invention: four that continue the task (``inspect``, ``navigate``, ``pickup``,
``drop``) and four that end the turn or hand control back to the user
(``report``, ``ask_clarification``, ``chat``, ``stop``).

    >>> import actions
    >>> actions.labels()
    ['inspect', 'navigate', 'pickup', 'drop', 'report', 'ask_clarification',
     'chat', 'stop']

**Why the descriptions are short.** Laya's option budget is ``head_max_len``
(192 tokens by default) shared across every option, and the documentation
states the cost plainly: "on the English checkpoint a 2-option question leaves
483 tokens for the state and a 100-option one leaves 100". An eight-action
vocabulary leaves roughly 150 tokens for the state, and longer descriptions
eat into that. Hence one short clause each, and ``test_actions.py`` pins a
length limit so a future edit cannot quietly starve the state.

**Why not just list the proposal's actions and stop there.** A label is only
usable if something can execute it. ``capability`` records which actions the
current sim stack can actually perform. ``pickup`` and ``drop`` *are*
executable now: ``sim/nav/grasp.py`` drives the gripper controller
(``/gripper_controller/joint_trajectory``, ``r_joint``; ``l_joint`` follows by
mimic) and the arm controller, mirroring ``room_nav.set_arm()``'s
wait-until-reached pattern, and verifies the result from the object's live
pose before reporting anything. ``capability='none'`` is reserved for
"this stack cannot do it at all" - never for "not implemented yet".

Source for the question schema and option budget:
https://nandhakishorm.github.io/laya/reference/agent/ (``system_one``)
"""

import sys

# Ordered so the ids are stable across runs; order is also the order Laya sees.
# ``what`` is the text Laya is shown, so it is written for the model, not for
# a human reading the source. Keep each to one clause.
ACTIONS = {
    'inspect': dict(
        terminal=False,
        what='look at a table or room to find what is on it',
        args=('room',),
        capability='sim',
    ),
    'navigate': dict(
        terminal=False,
        what='go to a place without looking at anything there',
        args=('room',),
        capability='sim',
    ),
    'pickup': dict(
        terminal=False,
        what='grasp an object that was detected',
        args=('object',),
        capability='sim',   # grasp.py: gripper trajectory + verified attach
    ),
    'drop': dict(
        terminal=False,
        what='release the held object',
        args=('object',),
        capability='sim',
    ),
    'report': dict(
        terminal=True,
        what='recount what the camera already saw',
        args=(),
        capability='sim',
    ),
    'ask_clarification': dict(
        terminal=True,
        what='the request is too vague',
        args=(),
        capability='sim',
    ),
    'chat': dict(
        terminal=True,
        what='reply conversationally, not about what the robot sees',
        args=(),
        capability='sim',
    ),
    'stop': dict(
        terminal=True,
        what='quit, nothing more to do',
        args=(),
        capability='sim',
    ),
}

# Actions whose slots name a place, and the places the robot knows. These are
# room_nav's operator-facing stops (``waypoints.STOPS``), not the four camera
# poses: the living room needs two poses but is one place to the user.
ROOM_SLOTS = ('base', 'kitchen', 'living')

# ``capability`` values, and what the executor should do about them.
#   'sim'  - this stack can carry it out (room_nav.py drives, or grasp.py)
#   'none' - in the vocabulary, but *no* executor exists in this stack at
#            all. Reserved for "cannot", never for "not yet": an action with
#            a working executor is 'sim' even if it can still fail per-run
#            (a failed grasp is reported as a failure, not as 'none').
CAPABILITY = {
    'sim': 'room_nav.py / grasp.py can carry this out',
    'none': 'no executor in this stack; the robot must say so, not try',
}

# Longest option description allowed; see test_actions.py, which enforces it.
MAX_OPTION_CHARS = 60


def labels():
    """Every action label, in the order Laya sees them."""
    return list(ACTIONS)


def is_terminal(action):
    """True when the action ends the turn instead of continuing the task."""
    return ACTIONS[action]['terminal']


def available(action):
    """True when this stack can actually execute the action."""
    return ACTIONS[action]['capability'] == 'sim'


def action_question(extra_labels=None):
    """The ``choice`` question whose answer is the next action.

    Returned in the exact shape ``Agent.system_one`` takes - ``type``,
    ``instructions``, ``criteria`` - so it drops into a questions dict beside
    the slot questions with no translation.
    """
    criteria = {name: spec['what'] for name, spec in ACTIONS.items()}
    for name in extra_labels or ():
        # A caller may add an out-of-table label as an experiment; it lands
        # last so it cannot displace a real action's position in the enum.
        criteria.setdefault(name, 'something else')
    return {
        'type': 'choice',
        'instructions': 'What should the robot do next, given what it can see?',
        'criteria': criteria,
    }


def _object_question(candidate_labels):
    """Which detected object an action refers to.

    ``candidate_labels`` comes from the state (``state['labels']``), so the
    options are things the camera can actually distinguish. With fewer than
    two, the question is omitted rather than asked over invented options: a
    choice question with no honest options can only produce a confident guess,
    which is worse than no question at all.
    """
    names = [lab for lab in candidate_labels if lab]
    if len(names) < 2:
        return None
    return {
        'type': 'choice',
        'instructions': 'Which object does the user mean?',
        'criteria': {lab: 'the %s in view' % lab for lab in names},
    }


def slot_questions(action, candidate_labels=()):
    """Slot questions for ``action``, ready to merge into a questions dict.

    Laya answers every question in one forward pass and does not chain them,
    so an action's slots are asked in a second call once the action is known.
    That is why this takes the already-decided ``action``. Asking every slot
    up front would also work, but it lets the model answer "which object" for
    a ``stop``, and there is nothing to do with that answer.
    """
    if action not in ACTIONS:
        raise KeyError('unknown action %r (known: %s)'
                       % (action, ', '.join(ACTIONS)))
    wanted = ACTIONS[action]['args']
    out = {}
    if 'room' in wanted:
        out['room'] = {
            'type': 'choice',
            'instructions': 'Which location does this action apply to?',
            'criteria': {room: 'the %s' % room for room in ROOM_SLOTS},
        }
    if 'object' in wanted:
        q = _object_question(candidate_labels)
        if q is not None:
            out['object'] = q
    return out


def questions(candidate_labels=()):
    """The action question plus every slot question, for one-pass use.

    Prefer :func:`slot_questions` after an action is known; this exists for
    callers that would rather spend one forward pass and ignore the slots the
    decided action does not use.
    """
    out = {'action': action_question()}
    for name in ACTIONS:
        for slot, q in slot_questions(name, candidate_labels).items():
            out.setdefault(slot, q)
    return out


def to_command(action, slots=None):
    """Map a decision onto ``room_nav.py``'s request strings, or ``None``.

    This is the executor seam. ``room_nav`` already accepts ``1``/``2``/``3``
    for the three stops, so an action the sim can perform becomes one of those
    strings and nothing else in the codebase has to learn the vocabulary.
    ``pickup``/``drop`` become ``g:<object>``/``d:<object>`` tokens, which
    ``room_nav.dispatch`` hands to ``grasp.py`` (the grasp executor lives
    there so it can sequence open -> approach -> close -> attach -> verify;
    the token is just the hand-drivable spelling of the same call).
    ``None`` means "no keypress does this": a conversational action for the
    LLM lane (``report``, ``chat``, ``ask_clarification``, ``stop``), which
    the caller dispatches itself, or a slot-less drive/grasp with nowhere to
    go and nothing to grasp - the executor cannot act on those.
    """
    slots = slots or {}
    room = slots.get('room')
    key = {'base': '1', 'kitchen': '2', 'living': '3'}.get(room)
    if action in ('inspect', 'navigate'):
        # Reaching a stop *is* a scan in this stack (see room_nav.py), so
        # navigate has no distinct key; both mean "go to <room>". Without a
        # room there is nowhere to go, and the executor cannot act.
        return key
    if action in ('pickup', 'drop'):
        obj = slots.get('object')
        if not obj:
            return None
        return '%s:%s' % ('g' if action == 'pickup' else 'd', obj)
    return None


def request_token(action, slots=None):
    """Alias for :func:`to_command` - the token the executor sends."""
    return to_command(action, slots)


def describe():
    """One line per action, for the CLI and for docs."""
    lines = []
    for name, spec in ACTIONS.items():
        flag = 'ok ' if available(name) else '-- '
        lines.append('%s%-18s %-10s %s'
                     % (flag, name,
                        'terminal' if spec['terminal'] else 'continues',
                        spec['what']))
    return '\n'.join(lines)


def _main(argv):
    import argparse
    import json
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--questions', action='store_true',
                    help='print the question dict Laya is sent')
    ap.add_argument('--objects', nargs='*', default=(),
                    help='detected labels, for the object slot')
    args = ap.parse_args(argv)

    if args.questions:
        print(json.dumps(questions(args.objects), indent=2))
        return 0
    print(describe())
    return 0


if __name__ == '__main__':
    sys.exit(_main(sys.argv[1:]))