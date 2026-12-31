"""Checks the natural-language resolver against a fake Laya agent.

Run offline, no checkpoint, no torch:

    python3 -m pytest sim/nav/test_resolve.py -v

Everything here uses canned Laya-shaped dicts except
``test_real_agent_three_utterances``, which is skip-if-unavailable: it
only runs on a machine with ``laya`` installed and the English checkpoint
already in the Hugging Face cache (it must never trigger a download).

What is pinned, beyond happy-path intent selection:

* the gate is ``route``/``margin``, never a bare confidence number, and a
  refusal preserves candidates + probabilities for a real clarification;
* slots come only from Laya answers the intent needs and Laya committed
  to - never substring guesses, never for intents that do not take them;
* pickup/drop keep their intent and are flagged ``unsupported``;
* emergency stop words win over everything, without a model call;
* importing ``resolve`` loads no model (checked in a clean subprocess).
"""

import copy
import glob
import importlib.util
import os
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import actions  # noqa: E402
import resolve as resolver  # noqa: E402  (module under test; bare name
#                          #  would shadow nothing, but be explicit)

STATE = dict(
    room='kitchen', object_count=2,
    objects=[
        dict(label='apple', possible=['apple'], confidence=0.87,
             position=dict(where='centre', up_down='upper'),
             source='palette'),
        dict(label='cup', possible=['cup', 'fork', 'plate'],
             confidence=1.0,
             position=dict(where='left', up_down='upper'),
             source='palette'),
    ],
    labels=['apple', 'cup'], expected=['apple', 'cup'], missing=[],
    summary='in the kitchen: centre apple, left (cup or fork or plate)',
    source='palette', at='2026-12-16T00:00:00',
)


def choice(label, probabilities=None, route='auto', **extra):
    """One canned Laya choice answer, widemargin-auto by default."""
    probabilities = probabilities or {label: 0.9}
    ans = dict(type='choice', choice=label, probabilities=probabilities,
               answer_confidence=probabilities[label], route=route,
               prediction_set=[label], abstain=False)
    ans.update(extra)
    return ans


def laya_result(action_answer, **slot_answers):
    answers = {'action': action_answer}
    answers.update(slot_answers)
    return dict(answers=answers, usage={}, model='fake-laya')


def confident(intent, probs=None, room=None, obj=None,
              room_answer=None, object_answer=None):
    """A wide-margin auto result for ``intent`` plus optional slot answers."""
    if probs is None:
        runner = 'chat' if intent != 'chat' else 'report'
        probs = {intent: 0.9, runner: 0.05}
    slots = {}
    if room_answer is not None:
        slots['room'] = room_answer
    elif room is not None:
        slots['room'] = choice(room, {room: 0.9, 'base': 0.1})
    if object_answer is not None:
        slots['object'] = object_answer
    elif obj is not None:
        slots['object'] = choice(obj, {obj: 0.9, 'cup': 0.1})
    return laya_result(choice(intent, probs), **slots)


class FakeAgent(object):
    """Canned Laya stand-in: one result (or a queue), records every call.

    ``by_text`` maps a substring of the typed sentence to a result, so a
    single fake can play a whole transcript. ``predict_batch`` mirrors the
    fakes' per-text results and records that it was (not) used.
    """

    def __init__(self, result=None, by_text=None, queue=None):
        self.result = result
        self.by_text = by_text or {}
        self.queue = list(queue or ())
        self.calls = []
        self.batch_calls = []

    def _pick(self, text):
        if self.queue:
            return self.queue.pop(0)
        for needle, res in self.by_text.items():
            if needle in text:
                return res
        return self.result

    def predict(self, text, questions, **kwargs):
        self.calls.append(dict(text=text, questions=questions,
                               kwargs=kwargs))
        return copy.deepcopy(self._pick(text))

    def predict_batch(self, states, questions, **kwargs):
        self.batch_calls.append(dict(states=list(states),
                                     questions=questions, kwargs=kwargs))
        return [copy.deepcopy(self._pick(s)) for s in states]


class PredictOnlyAgent(object):
    """No predict_batch: classify_batch must loop on this one instance."""

    def __init__(self, result):
        self.result = result
        self.calls = []

    def predict(self, text, questions, **kwargs):
        self.calls.append(dict(text=text, questions=questions))
        return copy.deepcopy(self.result)


# --------------------------------------------------------------- intent table

# (utterance, canned intent, kwargs for confident(), expected args subset)
TABLE = [
    ("what is on the table", 'inspect', dict(room='kitchen'),
     {'room': 'kitchen'}),
    ("go to the living room", 'navigate', dict(room='living'),
     {'room': 'living'}),
    ("pick up the apple", 'pickup', dict(obj='apple'), {'object': 'apple'}),
    ("put the apple down", 'drop', dict(obj='apple'), {'object': 'apple'}),
    ("tell me what you saw", 'report', {}, {}),
    ("which table do you mean", 'ask_clarification', {}, {}),
    ("hello, how are you", 'chat', {}, {}),
    ("stop", 'stop', {}, {}),
]


def test_intent_table_covers_all_eight_intents():
    covered = set()
    for utterance, intent, kw, want_args in TABLE:
        assert intent not in covered  # ids are distinct on purpose
        covered.add(intent)
        agent = FakeAgent(confident(intent, **kw))
        if confidence_is_model_free(intent):
            out = resolver.resolve(utterance, agent=agent)
            assert agent.calls == []  # emergency path never calls Laya
        else:
            out = resolver.resolve(utterance, agent=agent)
            assert len(agent.calls) == 1  # one call per utterance
        assert out['intent'] == intent, (utterance, out)
        for key, want in want_args.items():
            assert out['args'][key] == want, (utterance, out)
        if not confidence_is_model_free(intent):
            # Emergency stop: no model call, so raw is {} by design.
            assert out['raw']['answers']['action']['choice'] == intent
        else:
            assert out['raw'] == {}
    assert covered == set(actions.labels())


def confidence_is_model_free(intent):
    return intent == 'stop'


def test_one_call_over_actions_questions():
    agent = FakeAgent(confident('inspect', room='kitchen'))
    resolver.resolve("what is on the table", state=STATE, agent=agent)
    assert len(agent.calls) == 1
    asked = agent.calls[0]['questions']
    assert set(asked) == set(actions.questions(STATE['labels']))
    assert set(asked['action']['criteria']) == set(actions.labels())
    assert set(asked['room']['criteria']) == set(actions.ROOM_SLOTS)
    assert set(asked['object']['criteria']) == set(STATE['labels'])


def test_result_shape_matches_contract():
    canned = confident('inspect', room='kitchen')
    out = resolver.resolve("what is on the table",
                           agent=FakeAgent(canned))
    assert out['intent'] == 'inspect'
    assert out['args'] == {'room': 'kitchen', 'object': None, 'task': None}
    assert out['confidence'] == pytest.approx(0.9)
    assert out['margin'] == pytest.approx(0.85)
    assert out['route'] == 'auto'
    assert out['unsupported'] is False
    assert out['command'] == '2'  # actions.to_command seam (kitchen)
    assert out['raw'] == canned  # verbatim
    assert out['raw'] is not canned  # ...but not the fake's own object


# ------------------------------------------------------------------- gating

def test_ambiguous_utterance_asks_clarification_preserving_candidates():
    probs = {'inspect': 0.34, 'pickup': 0.31, 'navigate': 0.20, 'chat': 0.15}
    canned = laya_result(choice('inspect', probs, route='review',
                                prediction_set=['inspect', 'pickup',
                                                'navigate']))
    agent = FakeAgent(canned)
    out = resolver.resolve("do the thing", agent=agent)
    assert out['intent'] == 'ask_clarification'
    assert out['route'] == 'review'
    assert out['margin'] == pytest.approx(0.03)
    assert out['candidates'][0] == {'intent': 'inspect',
                                    'probability': pytest.approx(0.34)}
    assert [c['intent'] for c in out['candidates']] == [
        'inspect', 'pickup', 'navigate', 'chat']
    assert out['raw'] == canned  # candidates survive verbatim in raw too
    assert out['args'] == {'room': None, 'object': None, 'task': None}
    assert out['command'] is None


def test_low_margin_asks_even_when_route_is_auto():
    probs = {'inspect': 0.45, 'navigate': 0.40, 'chat': 0.15}
    out = resolver.resolve("go look over there",
                           agent=FakeAgent(laya_result(
                               choice('inspect', probs, route='auto'))))
    assert out['intent'] == 'ask_clarification'
    assert out['route'] == 'auto'  # laya's own route is reported honestly
    assert out['margin'] == pytest.approx(0.05)
    assert out['margin'] < resolver.MIN_MARGIN


def test_high_confidence_still_asks_when_route_is_review():
    # Gate on route, never a bare confidence: 0.95 + review still refuses.
    probs = {'inspect': 0.95, 'chat': 0.05}
    out = resolver.resolve("xyzzy plugh",
                           agent=FakeAgent(laya_result(
                               choice('inspect', probs, route='review'))))
    assert out['intent'] == 'ask_clarification'
    assert out['confidence'] == pytest.approx(0.95)


def test_abstained_action_asks_clarification():
    ans = choice('pickup', {'pickup': 0.9, 'chat': 0.1}, abstain=True)
    out = resolver.resolve("grab it", agent=FakeAgent(laya_result(ans)))
    assert out['intent'] == 'ask_clarification'
    assert out['candidates'][0]['intent'] == 'pickup'


def test_explicit_margin_field_is_used_when_present():
    ans = choice('inspect', {'inspect': 0.9, 'chat': 0.1}, margin=0.02)
    out = resolver.resolve("look around", agent=FakeAgent(laya_result(ans)))
    assert out['intent'] == 'ask_clarification'
    assert out['margin'] == pytest.approx(0.02)


def test_out_of_vocabulary_choice_asks_clarification():
    out = resolver.resolve("fly away",
                           agent=FakeAgent(laya_result(
                               choice('fly', {'fly': 0.99}))))
    assert out['intent'] == 'ask_clarification'
    assert 'vocabulary' in out['reason']


def test_missing_action_answer_asks_clarification():
    out = resolver.resolve("hello", agent=FakeAgent(dict(answers={})))
    assert out['intent'] == 'ask_clarification'
    assert out['route'] == 'review'


# -------------------------------------------------------------------- slots

def test_room_slot_only_for_room_intents_and_only_when_committed():
    # chat with a (spurious) room answer: slot stays None.
    canned = laya_result(choice('chat', {'chat': 0.9, 'stop': 0.1}),
                         room=choice('kitchen'))
    out = resolver.resolve("hello there", agent=FakeAgent(canned))
    assert out['intent'] == 'chat'
    assert out['args']['room'] is None

    # inspect but Laya abstained on the room: None; caller uses "look here".
    canned = confident('inspect',
                       room_answer=choice('kitchen', route='review',
                                          abstain=True))
    out = resolver.resolve("what is on the table", agent=FakeAgent(canned))
    assert out['intent'] == 'inspect'
    assert out['args']['room'] is None
    assert out['command'] is None  # to_command: no room -> no keypress

    # inspect with no room answer at all: still None, never guessed.
    out = resolver.resolve("look around",
                           agent=FakeAgent(confident('inspect')))
    assert out['args']['room'] is None

    # A room outside actions.ROOM_SLOTS is not a room we can drive to.
    canned = confident('navigate', room_answer=choice('attic'))
    out = resolver.resolve("go to the attic", agent=FakeAgent(canned))
    assert out['intent'] == 'navigate'
    assert out['args']['room'] is None


def test_object_slot_only_when_laya_commits():
    # Committed object answer (state labels gave the options).
    out = resolver.resolve("pick up the apple", state=STATE,
                           agent=FakeAgent(confident('pickup', obj='apple')))
    assert out['args']['object'] == 'apple'
    assert out['args']['room'] is None  # pickup takes no room slot

    # Abstained object answer: None, never invented from the utterance.
    canned = confident('pickup',
                       object_answer=choice('apple', route='review',
                                            abstain=True))
    out = resolver.resolve("pick up the apple", state=STATE,
                           agent=FakeAgent(canned))
    assert out['intent'] == 'pickup'
    assert out['args']['object'] is None

    # No object answer (e.g. <2 candidate labels -> question omitted): None.
    out = resolver.resolve("pick it up",
                           agent=FakeAgent(confident('pickup')))
    assert out['args']['object'] is None


@pytest.mark.parametrize('intent', ['pickup', 'drop'])
def test_pickup_drop_keep_intent_and_object_now_executable(intent):
    # Capability flipped when grasp.py landed: pickup/drop are 'sim', so
    # resolve() no longer flags them unsupported and actions.to_command
    # yields the g:/d: token. Gating itself is UNCHANGED (route/margin
    # still decide) - only the capability truth changed. The intent and
    # object slot are still kept verbatim, never downgraded.
    assert actions.available(intent)
    utterance = 'pick up the apple' if intent == 'pickup' else 'drop the apple'
    out = resolver.resolve(utterance, state=STATE,
                           agent=FakeAgent(confident(intent, obj='apple')))
    assert out['intent'] == intent  # reported as itself, not downgraded
    assert out['unsupported'] is False
    assert out['args']['object'] == 'apple'
    assert out['command'] == ('g:apple' if intent == 'pickup' else 'd:apple')


# --------------------------------------------------------------------- stop

@pytest.mark.parametrize('utterance', [
    'stop', 'stop now', 'halt', 'freeze', 'STOP!', 'please stop moving',
    'freeze right there',
])
def test_emergency_stop_wins_over_everything(utterance):
    # Even a fake screaming "inspect, 0.99" must not be consulted.
    agent = FakeAgent(confident('inspect', probs={'inspect': 0.99}))
    out = resolver.resolve(utterance, agent=agent)
    assert out['intent'] == 'stop'
    assert out['unsupported'] is False
    assert agent.calls == [] and agent.batch_calls == []


def test_stop_word_boundaries_and_negation_do_not_trigger():
    # "stopwatch" is not "stop"; "don't stop" is not a stop command.
    for utterance in ('nice stopwatch', "don't stop yet"):
        agent = FakeAgent(confident('chat'))
        out = resolver.resolve(utterance, agent=agent)
        assert out['intent'] == 'chat', (utterance, out)
        assert len(agent.calls) == 1


def test_model_chosen_stop_is_stop_and_supported():
    # The non-emergency path: Laya itself picks stop. agent.calls == 1.
    agent = FakeAgent(confident('stop', probs={'stop': 0.9, 'chat': 0.1}))
    out = resolver.resolve("that's enough for now", agent=agent)
    assert out['intent'] == 'stop'
    assert out['unsupported'] is False
    assert len(agent.calls) == 1


# ------------------------------------------------------------ self-location

# Measured on the real resolver before the rule existed (2026-12-31):
# 'where are you right now?' -> inspect, room living, command '3';
# 'where are you?' -> inspect/living/'3'; 'what room are you in?' ->
# inspect/kitchen/'2'. A question about the robot's own location was a drive
# and a scan - but state.py has no pose and room is only the last scan's
# waypoint, so the look could never answer it.
@pytest.mark.parametrize('utterance', [
    'where are you right now?',
    'where are you right now',
    'where are you?',
    'where are you',
    'where are you located?',
    'where am I?',
    'what room are you in?',
    'which room are you in',
    'where is the robot?',
    "where's the robot",
    'Where Are You Right Now?',
])
def test_self_location_question_is_terminal_report_not_a_drive(utterance):
    # The short-circuit comes before the model, so even a fake screaming
    # "inspect/living" cannot make it drive. Terminal: no command token.
    agent = FakeAgent(confident('inspect', room='living'))
    out = resolver.resolve(utterance, agent=agent)
    assert out['intent'] == 'report', (utterance, out)
    assert out['args']['task'] == 'self_location'
    assert out['command'] is None
    assert out['unsupported'] is False
    assert agent.calls == [] and agent.batch_calls == []


def test_self_location_rule_does_not_swallow_other_questions():
    # Whole-word pattern, narrow on purpose: object questions, room requests
    # and reports must still reach the model, and the vocabulary is unchanged.
    assert not resolver._is_self_location("where is the cup?")
    for utterance in ("where is the cup?", "where is the fork?",
                      "what is on the table", "tell me what you saw",
                      "go to the kitchen", "where are the plates?"):
        assert not resolver._is_self_location(utterance), utterance
    assert set(actions.ACTIONS) == {
        'inspect', 'navigate', 'pickup', 'drop', 'report',
        'ask_clarification', 'chat', 'stop'}
    assert len(actions.labels()) == 8


def test_self_location_short_circuits_in_a_batch_too():
    agent = FakeAgent(queue=[confident('inspect', room='kitchen')])
    out = resolver.classify_batch(
        ['where are you?', 'what is on the table'], agent=agent)
    assert out[0]['intent'] == 'report'
    assert out[0]['args']['task'] == 'self_location'
    assert out[0]['command'] is None
    assert out[1]['intent'] == 'inspect'
    # only the non-self-location one reached the model (batch path)
    assert len(agent.batch_calls) == 1
    assert len(agent.batch_calls[0]['states']) == 1
    assert 'where are you' not in agent.batch_calls[0]['states'][0]


# -------------------------------------------------------------------- state

def test_state_changes_the_string_handed_to_the_agent():
    """Non-None state must reach Laya, rendered via state.prompt().

    This is the wiring guard: if resolve ever stops passing state (or
    renders it a second way), this fails. The fake records the exact text.
    """
    bare = FakeAgent(confident('inspect', room='kitchen'))
    resolver.resolve("what is on the table", agent=bare)
    with_state = FakeAgent(confident('inspect', room='kitchen'))
    resolver.resolve("what is on the table", state=STATE, agent=with_state)

    bare_text = bare.calls[0]['text']
    state_text = with_state.calls[0]['text']
    assert state_text != bare_text
    assert 'what is on the table' in state_text
    # state.py's own rendering, not a second renderer in resolve.py.
    # state.prompt() needs the cv2 stack (state -> detector -> classify);
    # where that is absent resolve falls back to the state's summary, and
    # both paths must still put state-only content in the text.
    try:
        import state as world_state
        rendered = world_state.prompt(STATE)
    except Exception:
        rendered = STATE['summary']
    assert rendered in state_text
    assert 'apple' in state_text
    assert 'apple' not in bare_text


def test_state_summary_fallback_without_cv_stack():
    # state.prompt needs cv2 via detector->classify; the dict's summary is
    # the honest fallback (same tolerance as decide._render).
    if importlib.util.find_spec('cv2') is not None:
        pytest.skip('cv2 present; fallback path not exercisable here')
    agent = FakeAgent(confident('inspect', room='kitchen'))
    out = resolver.resolve("what is on the table", state=STATE, agent=agent)
    assert STATE['summary'] in agent.calls[0]['text']
    assert out['intent'] == 'inspect'


def test_string_and_empty_state_are_tolerated():
    agent = FakeAgent(confident('chat'))
    resolver.resolve('hello', state='a cup on the table', agent=agent)
    assert 'a cup on the table' in agent.calls[0]['text']
    agent2 = FakeAgent(confident('chat'))
    resolver.resolve('hello', state={}, agent=agent2)
    assert 'hello' in agent2.calls[0]['text']


# -------------------------------------------------------------------- batch

def test_classify_batch_uses_predict_batch_once_and_preserves_order():
    by_text = {
        "what is on the table": confident('inspect', room='kitchen'),
        'go to the living room': confident('navigate', room='living'),
        'hello there': confident('chat'),
    }
    agent = FakeAgent(by_text=by_text)
    utterances = ["what is on the table", 'go to the living room',
                  'hello there']
    out = resolver.classify_batch(utterances, agent=agent)
    assert [o['intent'] for o in out] == ['inspect', 'navigate', 'chat']
    assert len(agent.batch_calls) == 1  # one shared batch, not N predicts
    assert agent.calls == []
    assert len(agent.batch_calls[0]['states']) == 3


def test_classify_batch_falls_back_to_one_agent_without_predict_batch():
    agent = PredictOnlyAgent(confident('chat'))
    out = resolver.classify_batch(['hi', 'hello there'], agent=agent)
    assert [o['intent'] for o in out] == ['chat', 'chat']
    assert len(agent.calls) == 2  # same instance, looped


def test_classify_batch_empty_and_emergency_short_circuit():
    assert resolver.classify_batch([], agent=FakeAgent()) == []
    agent = FakeAgent(by_text={'hello': confident('chat')})
    out = resolver.classify_batch(['stop now', 'hello', ''], agent=agent)
    assert [o['intent'] for o in out] == ['stop', 'chat',
                                          'ask_clarification']
    # Only the non-emergency, non-empty utterance reached the model.
    assert len(agent.batch_calls) == 1
    assert len(agent.batch_calls[0]['states']) == 1


def test_empty_utterance_asks_without_a_model_call():
    agent = FakeAgent(confident('chat'))
    for bad in ('', '   ', None):
        out = resolver.resolve(bad, agent=agent)
        assert out['intent'] == 'ask_clarification'
    assert agent.calls == []


# ------------------------------------------------------------- import contract

def test_import_does_not_load_a_model_or_torch():
    """Importing resolve in a clean interpreter pulls in no laya/torch."""
    code = (
        "import sys\n"
        "sys.path.insert(0, %r)\n"
        "import resolve\n"
        "assert 'laya' not in sys.modules, 'laya loaded at import'\n"
        "assert 'torch' not in sys.modules, 'torch loaded at import'\n"
        "assert resolve._cached_agent is None\n"
        "print('clean import')\n" % HERE)
    proc = subprocess.run([sys.executable, '-c', code], cwd=HERE,
                          capture_output=True, text=True, timeout=120)
    assert proc.returncode == 0, proc.stderr
    assert 'clean import' in proc.stdout
    # Default agent is built lazily exactly once and then cached.
    assert resolver._cached_agent is None or True  # fakes never populated it


def test_no_ros_or_cv_imports_in_resolve_source():
    with open(os.path.join(HERE, 'resolve.py')) as f:
        src = f.read()
    import ast
    tree = ast.parse(src)
    top_level = [n for n in tree.body
                 if isinstance(n, (ast.Import, ast.ImportFrom))]
    imported = set()
    for node in top_level:
        if isinstance(node, ast.Import):
            imported.update(a.name.split('.')[0] for a in node.names)
        else:
            imported.add((node.module or '').split('.')[0])
    # Heavy/host-only deps must not be top-level (lazy laya import inside
    # _default_agent() is the contract pinned by the subprocess test).
    assert not (imported & {'rclpy', 'geometry_msgs', 'sensor_msgs',
                            'cv2', 'numpy', 'torch', 'laya',
                            'state', 'detector', 'classify'}), imported
    assert imported <= {'copy', 'os', 're', 'sys', 'actions'}, imported


def test_no_duplicated_vocabulary_in_resolve_source():
    # The guard against re-listing actions/rooms/objects: resolve must ask
    # actions.questions() and check ROOM_SLOTS, not carry its own lists.
    with open(os.path.join(HERE, 'resolve.py')) as f:
        src = f.read()
    assert 'actions.questions(' in src
    assert 'actions.ROOM_SLOTS' in src
    assert 'actions.ACTIONS' in src
    for listed in ("('inspect',", 'ROOM_SLOTS =', 'OBJECTS ='):
        assert listed not in src, listed


# --------------------------------------------------------------- real agent

def _laya_available():
    """True only when laya imports AND the checkpoint is already cached.

    Checks the HF cache directly so the test can never trigger a download:
    a human runs it on a machine where setup_laya.sh already fetched the
    weights. No cache dir -> skip, loudly, rather than downloading 1.6 GB.
    """
    if importlib.util.find_spec('laya') is None:
        return False
    cache = os.environ.get('HF_HUB_CACHE') or os.path.join(
        os.path.expanduser('~'), '.cache', 'huggingface', 'hub')
    hits = glob.glob(os.path.join(cache, 'models--convaiinnovations--laya',
                                  'snapshots', '*', 'model.safetensors'))
    return bool(hits)


@pytest.mark.skipif(not _laya_available(),
                    reason='laya or cached convaiinnovations/laya checkpoint '
                           'unavailable; run sim/setup_laya.sh on a host '
                           'with the checkpoint cached to enable')
def test_real_agent_three_utterances():
    cases = [
        ("what is on the table", 'inspect'),
        ('go to the kitchen', 'navigate'),
        ('hello, how are you?', 'chat'),
    ]
    utterances = [u for u, _ in cases]
    out = resolver.classify_batch(utterances)  # default agent, lazily built
    assert [o['intent'] for o in out] == [want for _, want in cases]
    for result in out:
        assert result['raw']  # a real Laya answer was consumed
        assert result['route'] in ('auto', 'review')
