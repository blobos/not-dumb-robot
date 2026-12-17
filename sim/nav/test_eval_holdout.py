"""Shape guards for the holdout set. Fast, offline, no model.

    python3 -m pytest sim/nav/test_eval.py -q

Same rules as ``test_eval.py`` for the frozen set: this file pins the
holdout's *shape* (real intents, real stops, per-intent counts, the
ambiguous group, no duplicates, disjoint from the frozen set) and nothing
about accuracy. The measured run is explicit and needs the checkpoint:

    .venv/bin/python sim/nav/eval_holdout.py
"""

import os
import sys
from collections import Counter

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import actions  # noqa: E402
import eval_holdout as ho  # noqa: E402
import eval_intents as frozen  # noqa: E402
import waypoints  # noqa: E402

# Holdout shape as written 2026-12-17, before the second description retune.
EXPECTED_COUNTS = {
    'inspect': 12, 'navigate': 12, 'pickup': 12, 'drop': 12,
    'report': 12, 'ask_clarification': 10, 'chat': 12, 'stop': 12,
}
EXPECTED_N = 94


def test_every_utterance_maps_to_a_real_intent():
    for text, intent in ho.HOLDOUT:
        assert text and text.strip(), repr(text)
        assert intent in actions.ACTIONS, (text, intent)


def test_all_eight_intents_present_with_frozen_counts():
    counts = Counter(intent for _, intent in ho.HOLDOUT)
    assert dict(counts) == EXPECTED_COUNTS, counts
    assert len(ho.HOLDOUT) == EXPECTED_N


def test_no_duplicate_utterances():
    texts = [t for t, _ in ho.HOLDOUT]
    assert len(texts) == len(set(texts)), \
        [t for t, c in Counter(texts).items() if c > 1]


def test_holdout_and_frozen_sets_are_disjoint():
    """The whole point: a holdout that repeats a frozen line is not fresh."""
    a = {t.lower() for t, _ in ho.HOLDOUT}
    b = {t.lower() for t, _ in frozen.LABELED}
    assert not (a & b), sorted(a & b)


def test_room_utterances_name_real_stops():
    assert set(ho.HOLDOUT_ROOM.values()) == set(actions.ROOM_SLOTS)
    texts = dict(ho.HOLDOUT)
    for text, room in ho.HOLDOUT_ROOM.items():
        assert text in texts, text
        assert texts[text] in ('inspect', 'navigate'), (text, texts[text])
        assert room in waypoints.STOPS


def test_ambiguous_group_labelled_clarification():
    labeled = dict(ho.HOLDOUT)
    for text in ho.HOLDOUT_AMBIGUOUS:
        assert labeled.get(text) == 'ask_clarification', text
    n_ask = sum(1 for _, i in ho.HOLDOUT if i == 'ask_clarification')
    assert n_ask == len(ho.HOLDOUT_AMBIGUOUS)


def test_stop_group_includes_emergency_phrasings():
    stops = ' | '.join(t for t, i in ho.HOLDOUT if i == 'stop').lower()
    for word in ('stop', 'halt', 'freeze'):
        assert word in stops, (word, stops)


def test_importing_holdout_loads_no_model():
    import subprocess
    code = ("import sys; sys.path.insert(0, %r); import eval_holdout;"
            " assert 'laya' not in sys.modules and 'torch' not in sys.modules;"
            " print('clean')" % HERE)
    proc = subprocess.run([sys.executable, '-c', code], cwd=HERE,
                          capture_output=True, text=True, timeout=60)
    assert proc.returncode == 0, proc.stderr
    assert 'clean' in proc.stdout
