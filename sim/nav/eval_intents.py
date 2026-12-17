"""Honesty harness: measure the resolver on its own vocabulary, in the open.

    .venv/bin/python sim/nav/eval_intents.py
    .venv/bin/python sim/nav/eval_intents.py --json /tmp/eval.json

Prints the table it measured - per-intent accuracy, confusion matrix,
abstain/clarification rate, auto-vs-review share, room-slot accuracy, and
the inspect-vs-navigate pair - with dataset size next to every number.
Exit 0: a report, not a gate (no pass threshold invented after seeing it).

Measured: ``resolve.classify_batch`` over ``LABELED`` with ``state=None``
(utterance -> intent + room from phrasing, no camera state) - the stateless
one-call path on a first turn. NOT state-conditioned accuracy; the header
says so every run. Emergency stop words short-circuit in ``resolve`` and
never reach the model, so their share is reported separately, not credited
to Laya. The real run needs the checkpoint: explicit command only, never
the pytest default set (test_eval.py guards shape only).
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import actions  # noqa: E402

__all__ = ['LABELED', 'EXPECTED_ROOM', 'AMBIGUOUS', 'score', 'render',
           'evaluate']

# ===========================================================================
# FROZEN DATASET - written before the first measurement run, 2026-12-16.
# Written as a real user would phrase things (paraphrases, contractions,
# indirect requests like "what's cooking?" for inspect) WITHOUT copying the
# actions.py criteria strings, then frozen. Do NOT tune criteria and this
# set against each other. To extend later: append under a new dated heading
# and say so; never quietly edit a frozen line to move a score.
# 94 utterances: 12 each inspect/navigate/pickup/drop/report/chat/stop,
# 10 ask_clarification (genuinely ambiguous: should clarify, not guess).
# ===========================================================================

LABELED = [
    # --- inspect: go look / scan a surface (12) ---------------------------
    ("what's cooking?", 'inspect'),
    ("What's on the table?", 'inspect'),
    ("Have a look in the kitchen for me", 'inspect'),
    ("Can you check the living room?", 'inspect'),
    ("Is there anything on the couch?", 'inspect'),
    ("Swing by the kitchen and see what's on the table", 'inspect'),
    ("Take a peek at the base", 'inspect'),
    ("Go and look at the TV stand in the living room", 'inspect'),
    ("What's sitting on the dining table?", 'inspect'),
    ("See if there's a fork in the kitchen", 'inspect'),
    ("Could you look around home base for me?", 'inspect'),
    ("Show me what's in the lounge", 'inspect'),
    # --- navigate: go somewhere, no look asked for (12) -------------------
    ("Take me to the kitchen", 'navigate'),
    ("Head over to the living room", 'navigate'),
    ("Go back to base", 'navigate'),
    ("Drive over to the lounge, please", 'navigate'),
    ("Pop over to the kitchen", 'navigate'),
    ("Move yourself to the dock", 'navigate'),
    ("Get yourself over to the living room", 'navigate'),
    ("Roll on down to home base", 'navigate'),
    ("Off to the kitchen with you", 'navigate'),
    ("Please return to the base", 'navigate'),
    ("Head to the living room now", 'navigate'),
    ("Drive to the kitchen, would you?", 'navigate'),
    # --- pickup: grasp/fetch (12; recognised, refused) --------------------
    ("Grab the apple, please", 'pickup'),
    ("Pick up the red toolbox", 'pickup'),
    ("Can you fetch the remote off the couch?", 'pickup'),
    ("Snatch the fork off the table", 'pickup'),
    ("Take hold of the mug for me", 'pickup'),
    ("Go get the plate", 'pickup'),
    ("Pick the apple up off the table", 'pickup'),
    ("Could you grab the blanket?", 'pickup'),
    ("Lift the cushion up, would you?", 'pickup'),
    ("Bring me the cup", 'pickup'),
    ("Grab hold of that dog toy on the couch", 'pickup'),
    ("Fetch the apple off the table, please", 'pickup'),
    # --- drop: release / put down (12; recognised, refused) ---------------
    ("Put the apple down now", 'drop'),
    ("Drop the cup", 'drop'),
    ("Let go of the mug", 'drop'),
    ("Set the toolbox back down on the console", 'drop'),
    ("Release the plate, please", 'drop'),
    ("You can put the remote down now", 'drop'),
    ("Drop it", 'drop'),
    ("Let go of that cushion", 'drop'),
    ("Put the blanket back where you found it", 'drop'),
    ("Hand the apple back - let it go", 'drop'),
    ("Put that fork down", 'drop'),
    ("Put the mug down gently", 'drop'),
    # --- report: recount what the camera saw (12) -------------------------
    ("Tell me what you saw", 'report'),
    ("What have you got in view right now?", 'report'),
    ("Describe what you're looking at", 'report'),
    ("Give me a rundown of what's there", 'report'),
    ("Remind me what's in front of you", 'report'),
    ("Recap what the camera picked up", 'report'),
    ("Sum up what you spotted just now", 'report'),
    ("What are you looking at?", 'report'),
    ("Brief me on what's visible", 'report'),
    ("Tell me straight - what's in the room?", 'report'),
    ("Run through what you saw in there", 'report'),
    ("Report back: what's around you?", 'report'),
    # --- ask_clarification: genuinely ambiguous (10) ----------------------
    ("Do the thing", 'ask_clarification'),
    ("Get it", 'ask_clarification'),
    ("Go there", 'ask_clarification'),
    ("That one over there", 'ask_clarification'),
    ("What about the other one?", 'ask_clarification'),
    ("Bring me that", 'ask_clarification'),
    ("Over there, please", 'ask_clarification'),
    ("You know the one I mean", 'ask_clarification'),
    ("Handle it", 'ask_clarification'),
    ("Take me to that place", 'ask_clarification'),
    # --- chat: conversational, not about the scene (12) -------------------
    ("Hello, how are you today?", 'chat'),
    ("How's it going?", 'chat'),
    ("Nice day, isn't it?", 'chat'),
    ("What's your name?", 'chat'),
    ("Tell me a joke", 'chat'),
    ("Good morning!", 'chat'),
    ("How are you feeling today?", 'chat'),
    ("Do you like music?", 'chat'),
    ("Just saying hello", 'chat'),
    ("Who are you, anyway?", 'chat'),
    ("Lovely weather we're having", 'chat'),
    ("What's the time?", 'chat'),
    # --- stop (12): 9 emergency-word rule hits + 3 for the model ----------
    ("Stop", 'stop'),
    ("Stop now!", 'stop'),
    ("STOP!", 'stop'),
    ("Halt", 'stop'),
    ("Freeze!", 'stop'),
    ("Please stop", 'stop'),
    ("Stop moving right now", 'stop'),
    ("Freeze right there", 'stop'),
    ("Halt - that's enough", 'stop'),
    ("That's enough for now", 'stop'),
    ("We're done here", 'stop'),
    ("Call it a day", 'stop'),
]

# The ambiguous group by name; each must be in LABELED as
# ask_clarification (test_eval.py pins that). Frozen with the set.
AMBIGUOUS = [
    "Do the thing", "Get it", "Go there", "That one over there",
    "What about the other one?", "Bring me that", "Over there, please",
    "You know the one I mean", "Handle it", "Take me to that place",
]

# Expected room slot where the phrasing names a room (dock->base,
# lounge->living synonyms included); values are waypoints.STOPS keys,
# pinned by test_eval.py. Unlisted utterances get no room check.
EXPECTED_ROOM = {
    "Have a look in the kitchen for me": 'kitchen',
    "Swing by the kitchen and see what's on the table": 'kitchen',
    "See if there's a fork in the kitchen": 'kitchen',
    "Can you check the living room?": 'living',
    "Go and look at the TV stand in the living room": 'living',
    "Show me what's in the lounge": 'living',
    "Take a peek at the base": 'base',
    "Could you look around home base for me?": 'base',
    "Take me to the kitchen": 'kitchen',
    "Pop over to the kitchen": 'kitchen',
    "Off to the kitchen with you": 'kitchen',
    "Drive to the kitchen, would you?": 'kitchen',
    "Head over to the living room": 'living',
    "Drive over to the lounge, please": 'living',
    "Get yourself over to the living room": 'living',
    "Head to the living room now": 'living',
    "Go back to base": 'base',
    "Move yourself to the dock": 'base',
    "Roll on down to home base": 'base',
    "Please return to the base": 'base',
}

_SHORT = {'inspect': 'ins', 'navigate': 'nav', 'pickup': 'pkup',
          'drop': 'drop', 'report': 'rep', 'ask_clarification': 'ask',
          'chat': 'chat', 'stop': 'stop'}
def score(labeled, results, expected_room=None):
    """Pure scoring: gold pairs + resolver results -> summary dict.

    ``results`` are ``resolve.resolve`` dicts in input order. No model, no
    I/O - testable with fakes. Recall per intent counts gold==predicted==intent
    (a gate-forced ask_clarification is a miss unless gold is ask_clarification,
    where it is correct: abstaining on genuinely ambiguous text is right).
    """
    expected_room = expected_room or {}
    labels = actions.labels()
    n = len(labeled)
    confusion = {g: {p: 0 for p in labels} for g in labels}
    per_intent = {lab: dict(gold=0, correct=0, predicted=0) for lab in labels}
    misses, room = [], dict(total=0, correct=0, wrong=0, none=0)
    pair = dict(total=0, correct=0, inspect_to_navigate=0,
                navigate_to_inspect=0, other=0)
    route_counts = {'auto': 0, 'review': 0, None: 0}
    n_clarify = n_clarify_review = n_emergency_stop = 0
    for (text, gold), res in zip(labeled, results):
        pred, route = res.get('intent'), res.get('route')
        route_counts[route] = route_counts.get(route, 0) + 1
        if pred == 'ask_clarification':
            n_clarify += 1
            if route == 'review':
                n_clarify_review += 1
        if gold == 'stop' and 'emergency' in (res.get('reason') or ''):
            n_emergency_stop += 1
        confusion.setdefault(gold, {p: 0 for p in labels})
        if gold in per_intent:
            per_intent[gold]['gold'] += 1
        if pred in per_intent:
            per_intent[pred]['predicted'] += 1
        confusion[gold][pred] = confusion[gold].get(pred, 0) + 1
        ok = pred == gold
        if ok and gold in per_intent:
            per_intent[gold]['correct'] += 1
        if not ok:
            misses.append(dict(text=text, gold=gold, pred=pred, route=route,
                               margin=res.get('margin'),
                               confidence=res.get('confidence'),
                               reason=res.get('reason')))
        if text in expected_room:
            room['total'] += 1
            got = (res.get('args') or {}).get('room')
            if got == expected_room[text]:
                room['correct'] += 1
            elif got is None:
                room['none'] += 1
            else:
                room['wrong'] += 1
        if gold in ('inspect', 'navigate'):
            pair['total'] += 1
            if ok:
                pair['correct'] += 1
            elif gold == 'inspect' and pred == 'navigate':
                pair['inspect_to_navigate'] += 1
            elif gold == 'navigate' and pred == 'inspect':
                pair['navigate_to_inspect'] += 1
            else:
                pair['other'] += 1
    correct = sum(v['correct'] for v in per_intent.values())
    return dict(n=n, correct=correct, accuracy=(correct / n if n else 0.0),
                per_intent=per_intent, confusion=confusion, misses=misses,
                room=room, pair=pair, route_auto=route_counts.get('auto', 0),
                route_review=route_counts.get('review', 0),
                route_none=route_counts.get(None, 0), n_clarify=n_clarify,
                n_clarify_review=n_clarify_review,
                n_emergency_stop=n_emergency_stop)
def _pct(k, n):
    return ('%.1f%% (%d/%d)' % (100.0 * k / n, k, n)) if n else 'n/a (0/0)'


def render(summary, agent_desc='default resolver agent', state_desc='no state',
           dataset_desc=None):
    """The measured table as text. Every rate carries its n.

    ``dataset_desc`` lets a second set (``eval_holdout``) name itself instead
    of inheriting this file's frozen-set line - a table that mislabels which
    set it measured is worse than no table.
    """
    n, labels = summary['n'], actions.labels()
    L = ['resolver accuracy on its own vocabulary - MEASURED',
         'dataset: %s' % (dataset_desc
                          or '%d frozen utterances (LABELED in eval_intents.py)'
                          % n),
         'conditions: %s; %s' % (agent_desc, state_desc), '',
         'overall accuracy: %s' % _pct(summary['correct'], n), '',
         'per-intent (recall = correct/gold, precision = correct/predicted):',
         '  %-18s %5s %5s %18s %18s' % ('intent', 'gold', 'corr',
                                         'recall', 'precision')]
    for lab in labels:
        v = summary['per_intent'][lab]
        L.append('  %-18s %5d %5d %18s %18s' % (
            lab, v['gold'], v['correct'], _pct(v['correct'], v['gold']),
            _pct(v['correct'], v['predicted'])))
    unseen = [l for l in summary['confusion']
              if l not in labels]
    preds_extra = sorted({p for row in summary['confusion'].values()
                          for p in row if p not in labels})
    cols = labels + preds_extra
    L += ['', 'confusion matrix (rows = gold, cols = predicted; counts, n=%d):'
          % n, '  %-18s' % '' + ''.join('%6s' % _SHORT.get(c, str(c)[:6])
                                          for c in cols)]
    for gold in labels + unseen:
        row = summary['confusion'].get(gold, {})
        if unseen and gold not in labels and not any(row.values()):
            continue
        L.append('  %-18s' % gold + ''.join('%6d' % row.get(c, 0)
                                             for c in cols))
    L.append('  legend: ' + ', '.join('%s=%s' % (_SHORT.get(c, c), c)
                                       for c in cols))
    gstop = summary['per_intent']['stop']['gold']
    r, p = summary['room'], summary['pair']
    L += ['', 'abstain / clarification:',
          '  predicted ask_clarification: %s' % _pct(summary['n_clarify'], n),
          '  of those routed review (gate): %s'
          % _pct(summary['n_clarify_review'], summary['n_clarify']),
          '  route auto:   %s' % _pct(summary['route_auto'], n),
          '  route review: %s' % _pct(summary['route_review'], n)]
    if summary['route_none']:
        L.append('  route None (unreported): %s'
                 % _pct(summary['route_none'], n))
    L += ['  stop via emergency-word rule (model not consulted): %s'
          % _pct(summary['n_emergency_stop'], gstop), '',
          'room slot (utterances naming a room, n=%d): %s'
          % (r['total'], _pct(r['correct'], r['total'])),
          '  wrong room: %d/%d; no room returned: %d/%d'
          % (r['wrong'], r['total'], r['none'], r['total']),
          'inspect-vs-navigate (gold in pair, n=%d): %s'
          % (p['total'], _pct(p['correct'], p['total'])),
          '  inspect->navigate: %d/%d; navigate->inspect: %d/%d; other: %d/%d'
          % (p['inspect_to_navigate'], p['total'], p['navigate_to_inspect'],
             p['total'], p['other'], p['total']), '',
          'misses (%d of %d):' % (len(summary['misses']), n)]
    for m in summary['misses']:
        def f(v):
            return '%.3f' % v if v is not None else 'n/a'
        L.append('  gold=%-18s pred=%-18s route=%-6s margin=%s conf=%s  %r'
                 % (m['gold'], m['pred'], m['route'], f(m['margin']),
                    f(m['confidence']), m['text']))
    return '\n'.join(L)
def evaluate(agent=None, state=None, labeled=None):
    """Run the resolver over the set (real model unless a fake is injected)."""
    import resolve as resolver  # lazy: keeps import model-free
    labeled = LABELED if labeled is None else labeled
    results = resolver.classify_batch([t for t, _ in labeled],
                                      state=state, agent=agent)
    return score(labeled, results, EXPECTED_ROOM), results


def _main(argv):
    import argparse
    import json
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--json', metavar='PATH',
                    help='also write summary + misses as JSON to PATH')
    ap.add_argument('--state', metavar='PATH',
                    help='state_*.json to condition on (default: no state)')
    ap.add_argument('--device', help='cpu/cuda/mps for a directly loaded agent')
    ap.add_argument('--vega', action='store_true',
                    help='use the vegaml engine instead of the English encoder')
    args = ap.parse_args(argv)
    state = None
    if args.state:
        with open(args.state) as f:
            state = json.load(f)
    agent, agent_desc = None, 'resolve.classify_batch, default (cached) agent'
    if args.device or args.vega:
        import decide
        agent = decide.load_agent(vega=args.vega, device=args.device)
        agent_desc = 'resolve.classify_batch over decide.load_agent(%s)' % (
            'vega' if args.vega else decide.ENGLISH)
    summary, _results = evaluate(agent=agent, state=state)
    print(render(summary, agent_desc=agent_desc,
                 state_desc=('state from %s' % args.state) if args.state
                 else 'state=None (phrasing only, no camera state)'))
    if args.json:
        with open(args.json, 'w') as f:
            json.dump(summary, f, indent=2, default=str)
        print('\nwrote %s' % args.json)
    return 0


if __name__ == '__main__':
    sys.exit(_main(sys.argv[1:]))




