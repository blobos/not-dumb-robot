"""Second, untouched holdout: fresh phrasing written before tuning began.

    .venv/bin/python sim/nav/eval_holdout.py
    .venv/bin/python sim/nav/eval_holdout.py --json /tmp/holdout.json

``eval_intents.LABELED`` is the frozen set: 94 utterances written before the
first measurement and never edited. It is also the set any description
retune is judged against, which makes it a training surface in practice even
when nobody edits a line of it. So when the action descriptions were tuned a
second time (2026-12-17), this file was written first, committed before the
tuning commit, and left alone afterwards: new phrasings for the same eight
intents, same per-intent counts (12/12/12/12/12/10/12/12 = 94), written the
way a person would say them, with no line copied from the frozen set (a test
pins the two sets disjoint).

Scoring and rendering are *reused* from ``eval_intents`` (``score``,
``render``) so the two sets are measured by the same arithmetic; only the
utterances and the expected-room table are new. Read the two numbers side by
side. A frozen-set gain with a flat holdout is overfitting, not progress.

Conditions are identical to the frozen run: ``resolve.classify_batch`` with
``state=None`` (phrasing only), emergency words short-circuited before the
model, real checkpoint ``convaiinnovations/laya``.
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import eval_intents as frozen  # noqa: E402  (score/render, never LABELED)

__all__ = ['HOLDOUT', 'HOLDOUT_ROOM', 'HOLDOUT_AMBIGUOUS', 'evaluate']

# ===========================================================================
# HOLDOUT - written 2026-12-17, BEFORE the description retune that follows
# it in git history. Do not edit, do not tune against it, do not read it
# while editing actions.py. To extend later: append under a new dated
# heading and say so.
# ===========================================================================

HOLDOUT = [
    # --- inspect: go look / scan a surface now (12) -----------------------
    ("Take a look around the kitchen, please", 'inspect'),
    ("Go see what's sitting on the coffee table", 'inspect'),
    ("Could you check out the living room?", 'inspect'),
    ("Scan the kitchen for me", 'inspect'),
    ("Check whether there's anything on the dining table", 'inspect'),
    ("Look at the TV stand", 'inspect'),
    ("See what's on the couch", 'inspect'),
    ("Run over to the lounge and have a look", 'inspect'),
    ("What's that on the table?", 'inspect'),
    ("Take a peek inside the lounge", 'inspect'),
    ("Go inspect the living room", 'inspect'),
    ("Sweep the kitchen with your camera", 'inspect'),
    # --- navigate: go somewhere, no look asked for (12) -------------------
    ("Make your way to the kitchen", 'navigate'),
    ("Get to the living room", 'navigate'),
    ("Return to your dock", 'navigate'),
    ("Go over to the lounge", 'navigate'),
    ("Head back to base, please", 'navigate'),
    ("Take yourself to the kitchen", 'navigate'),
    ("Drive into the living room", 'navigate'),
    ("Navigate to the base station", 'navigate'),
    ("Go and stand in the kitchen", 'navigate'),
    ("Wheel yourself over to the living room", 'navigate'),
    ("Come back to base", 'navigate'),
    ("Position yourself in the lounge", 'navigate'),
    # --- pickup: grasp / fetch (12) --------------------------------------
    ("Grab the fork", 'pickup'),
    ("Pick the toolbox up", 'pickup'),
    ("Fetch me the remote", 'pickup'),
    ("Can you get me the plate?", 'pickup'),
    ("Snatch up the cushion", 'pickup'),
    ("Grab hold of the mug", 'pickup'),
    ("Bring the blanket over here", 'pickup'),
    ("Lift the dog toy off the couch", 'pickup'),
    ("Collect the apple from the table", 'pickup'),
    ("Take the cup off the table", 'pickup'),
    ("Go and get the toolbox", 'pickup'),
    ("Would you grab the cushion for me?", 'pickup'),
    # --- drop: release / put down (12) -----------------------------------
    ("Put the fork down", 'drop'),
    ("Release the cup", 'drop'),
    ("Let the blanket go", 'drop'),
    ("Set the mug down", 'drop'),
    ("Drop the apple here", 'drop'),
    ("Put the toolbox back on the shelf", 'drop'),
    ("You can let go now", 'drop'),
    ("Lay the remote down", 'drop'),
    ("Set it down on the table", 'drop'),
    ("Put that plate down, please", 'drop'),
    ("Place the cup on the table", 'drop'),
    ("Let go of the fork", 'drop'),
    # --- report: recount what the camera already saw (12) -----------------
    ("Tell me what you found", 'report'),
    ("What did you see?", 'report'),
    ("Give me the rundown", 'report'),
    ("What's in your view?", 'report'),
    ("Describe the scene", 'report'),
    ("Recount what you noticed", 'report'),
    ("What were you looking at?", 'report'),
    ("List what you can see", 'report'),
    ("Tell me again what's in front of you", 'report'),
    ("What did the camera show?", 'report'),
    ("Summarise what you saw", 'report'),
    ("Give me the report on the room", 'report'),
    # --- ask_clarification: genuinely ambiguous (10) ---------------------
    ("Do that", 'ask_clarification'),
    ("Grab it", 'ask_clarification'),
    ("Over here", 'ask_clarification'),
    ("The other one", 'ask_clarification'),
    ("Sort it out", 'ask_clarification'),
    ("Take it", 'ask_clarification'),
    ("That thing", 'ask_clarification'),
    ("You know what I mean", 'ask_clarification'),
    ("Do the usual", 'ask_clarification'),
    ("Go to the place", 'ask_clarification'),
    # --- chat: conversational, not about the scene (12) ------------------
    ("Hey there!", 'chat'),
    ("How are you doing?", 'chat'),
    ("What's up?", 'chat'),
    ("Tell me something interesting", 'chat'),
    ("Do you have a favourite colour?", 'chat'),
    ("Good evening", 'chat'),
    ("Who made you?", 'chat'),
    ("How old are you?", 'chat'),
    ("Are you happy?", 'chat'),
    ("Thanks a lot!", 'chat'),
    ("What day is it today?", 'chat'),
    ("Can you sing?", 'chat'),
    # --- stop (12): 9 emergency-word rule hits + 3 for the model ---------
    ("Stop this", 'stop'),
    ("Stop it", 'stop'),
    ("Halt now", 'stop'),
    ("Freeze", 'stop'),
    ("Please freeze", 'stop'),
    ("Stop right there", 'stop'),
    ("Halt, please", 'stop'),
    ("Freeze immediately", 'stop'),
    ("Just stop", 'stop'),
    ("That will do", 'stop'),
    ("I'm finished", 'stop'),
    ("Enough, thank you", 'stop'),
]

# Utterances that name a room, with the waypoint stop they must resolve to.
# Same rules as the frozen set: ``lounge`` -> living, ``dock``/``base station``
# -> base, because those are synonyms of the three stops the robot knows.
HOLDOUT_ROOM = {
    "Take a look around the kitchen, please": 'kitchen',
    "Scan the kitchen for me": 'kitchen',
    "Sweep the kitchen with your camera": 'kitchen',
    "Could you check out the living room?": 'living',
    "Run over to the lounge and have a look": 'living',
    "Take a peek inside the lounge": 'living',
    "Go inspect the living room": 'living',
    "Make your way to the kitchen": 'kitchen',
    "Take yourself to the kitchen": 'kitchen',
    "Go and stand in the kitchen": 'kitchen',
    "Get to the living room": 'living',
    "Go over to the lounge": 'living',
    "Drive into the living room": 'living',
    "Wheel yourself over to the living room": 'living',
    "Position yourself in the lounge": 'living',
    "Return to your dock": 'base',
    "Head back to base, please": 'base',
    "Navigate to the base station": 'base',
    "Come back to base": 'base',
}

HOLDOUT_AMBIGUOUS = [
    "Do that", "Grab it", "Over here", "The other one", "Sort it out",
    "Take it", "That thing", "You know what I mean", "Do the usual",
    "Go to the place",
]


def evaluate(agent=None, state=None, labeled=None):
    """Run the resolver over the holdout (real model unless injected)."""
    import resolve as resolver  # lazy, as in eval_intents
    labeled = HOLDOUT if labeled is None else labeled
    results = resolver.classify_batch([t for t, _ in labeled],
                                      state=state, agent=agent)
    return frozen.score(labeled, results, HOLDOUT_ROOM), results


def _main(argv):
    import argparse
    import json
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--json', metavar='PATH',
                    help='also write summary + misses as JSON to PATH')
    ap.add_argument('--state', metavar='PATH',
                    help='state_*.json to condition on (default: no state)')
    ap.add_argument('--device', help='cpu/cuda/mps for a directly loaded agent')
    args = ap.parse_args(argv)
    state = None
    if args.state:
        with open(args.state) as f:
            state = json.load(f)
    agent = None
    if args.device:
        import decide
        agent = decide.load_agent(device=args.device)
    summary, _results = evaluate(agent=agent, state=state)
    print(frozen.render(
        summary, agent_desc='resolve.classify_batch, default (cached) agent',
        state_desc=('state from %s' % args.state) if args.state
        else 'state=None (phrasing only, no camera state)',
        dataset_desc='%d HOLDOUT utterances (HOLDOUT in eval_holdout.py)'
                     % len(HOLDOUT)))
    print('\nHOLDOUT SET - never tuned against; compare with the frozen number,'
          ' and report both.')
    if args.json:
        with open(args.json, 'w') as f:
            json.dump(summary, f, indent=2, default=str)
        print('wrote %s' % args.json)
    return 0


if __name__ == '__main__':
    sys.exit(_main(sys.argv[1:]))
