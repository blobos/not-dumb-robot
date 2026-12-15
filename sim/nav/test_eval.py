"""Shape guards for the frozen eval set. Fast, offline, no model.

    python3 -m pytest sim/nav/test_eval.py -q

These tests validate the *shape* of ``eval_intents.LABELED`` only: every
utterance maps to a real action, every room-checked utterance names a real
stop, the ambiguous group is present and labelled ask_clarification, and
the counts cannot quietly collapse to one intent. They deliberately say
nothing about accuracy - the measured run is an explicit command
(``.venv/bin/python sim/nav/eval_intents.py``), because it needs the
checkpoint and would make CI slow and network-dependent. Score/render
arithmetic is also pinned here with fakes, since that needs no weights.
"""

import os
import sys
from collections import Counter

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import actions  # noqa: E402
import eval_intents as ev  # noqa: E402
import waypoints  # noqa: E402

# Frozen-set shape as committed 2026-12-16. Changing these numbers means
# editing the frozen set - allowed only as a deliberate, dated extension.
EXPECTED_COUNTS = {
    'inspect': 12, 'navigate': 12, 'pickup': 12, 'drop': 12,
    'report': 12, 'ask_clarification': 10, 'chat': 12, 'stop': 12,
}
EXPECTED_N = 94


def test_every_utterance_maps_to_a_real_intent():
    for text, intent in ev.LABELED:
        assert text and text.strip(), repr(text)
        assert intent in actions.ACTIONS, (text, intent)
        assert intent in actions.labels()


def test_all_eight_intents_present_not_one_intent_repeated():
    counts = Counter(intent for _, intent in ev.LABELED)
    assert set(counts) == set(actions.labels()), counts
    assert max(counts.values()) < len(ev.LABELED)  # not one intent repeated
    assert len(set(counts)) == 8


def test_per_intent_counts_are_the_frozen_10_to_15():
    counts = Counter(intent for _, intent in ev.LABELED)
    assert dict(counts) == EXPECTED_COUNTS, counts
    assert len(ev.LABELED) == EXPECTED_N
    for intent, n in counts.items():
        assert 10 <= n <= 15, (intent, n)


def test_no_duplicate_utterances():
    texts = [t for t, _ in ev.LABELED]
    assert len(texts) == len(set(texts)), \
        [t for t, c in Counter(texts).items() if c > 1]


def test_room_utterances_name_real_stops():
    assert set(ev.EXPECTED_ROOM.values()) <= set(waypoints.STOPS), \
        ev.EXPECTED_ROOM
    # All three rooms are covered by the room-slot check.
    assert set(ev.EXPECTED_ROOM.values()) == set(waypoints.STOPS)
    assert set(ev.EXPECTED_ROOM.values()) == set(actions.ROOM_SLOTS)
    texts = dict(ev.LABELED)
    for text, room in ev.EXPECTED_ROOM.items():
        assert text in texts, text
        assert texts[text] in ('inspect', 'navigate'), (text, texts[text])
        assert room in waypoints.STOPS


def test_ambiguous_group_is_nonempty_and_labelled_clarification():
    assert len(ev.AMBIGUOUS) >= 3, ev.AMBIGUOUS
    labeled = dict(ev.LABELED)
    for text in ev.AMBIGUOUS:
        assert labeled.get(text) == 'ask_clarification', text
    n_ask = sum(1 for _, i in ev.LABELED if i == 'ask_clarification')
    assert n_ask == len(ev.AMBIGUOUS) >= 3


def test_stop_group_includes_emergency_phrasings():
    stops = [t for t, i in ev.LABELED if i == 'stop']
    assert len(stops) >= 3
    lowered = ' | '.join(stops).lower()
    for word in ('stop', 'halt', 'freeze'):
        assert word in lowered, (word, stops)


def _res(intent, route='auto', room=None, reason=None):
    return dict(intent=intent, route=route, margin=0.8, confidence=0.9,
                args=dict(room=room, object=None, task=None),
                reason=reason)


def test_score_and_render_with_fakes():
    labeled = [("What's on the table?", 'inspect'),
               ("Take me to the kitchen", 'navigate'),
               ("Do the thing", 'ask_clarification'),
               ("Stop", 'stop')]
    rooms = {"What's on the table?": 'kitchen',
             "Take me to the kitchen": 'kitchen'}
    results = [_res('inspect', room='kitchen'),
               _res('ask_clarification', route='review'),
               _res('inspect', route='review'),
               _res('stop', reason='emergency stop word')]
    s = ev.score(labeled, results, rooms)
    assert s['n'] == 4 and s['correct'] == 2
    assert s['per_intent']['inspect'] == dict(gold=1, correct=1, predicted=2)
    assert s['pair'] == dict(total=2, correct=1, inspect_to_navigate=0,
                             navigate_to_inspect=0, other=1)
    assert s['room'] == dict(total=2, correct=1, wrong=0, none=1)
    assert s['n_clarify'] == 1 and s['n_clarify_review'] == 1
    assert s['n_emergency_stop'] == 1
    assert s['confusion']['navigate']['ask_clarification'] == 1
    text = ev.render(s)
    assert '2/4' in text and '1/2' in text  # n travels with every rate
    assert 'confusion matrix' in text and 'misses (2 of 4)' in text


def test_importing_eval_loads_no_model():
    import subprocess
    code = ("import sys; sys.path.insert(0, %r); import eval_intents;"
            " assert 'laya' not in sys.modules and 'torch' not in sys.modules;"
            " print('clean')" % HERE)
    proc = subprocess.run([sys.executable, '-c', code], cwd=HERE,
                          capture_output=True, text=True, timeout=60)
    assert proc.returncode == 0, proc.stderr
    assert 'clean' in proc.stdout
