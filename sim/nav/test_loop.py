"""Checks the closed loop: utterance -> resolve -> execute -> fresh state.

Run offline, no sim, no checkpoint, no torch:

    python3 -m pytest sim/nav/test_loop.py -v

The two-turn scenario is the proposal's own (Docs/Proposal.md scenario 2):
"Grab what's on the table" -> inspect -> state [apple, cup] -> next is
ask_clarification with both named; "Grab the apple" -> pickup -> unsupported.

Everything is fakes at the two seams step() is built on: a canned Laya
agent (same shape as test_resolve.py's) and a fake execute returning a
canned fresh state. Also pinned: a step whose fresh state is None is a
failure to report, never a success; reply() is deterministic template
prose over state['summary']/['missing']; terminal/review intents never
reach the executor.
"""

import copy
import json
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import loop  # noqa: E402  (module under test)


@pytest.fixture(autouse=True)
def _prose_lane_off(monkeypatch):
    """Hermetic: no test here may touch a live ollama. Disabling the lane
    makes _generate() return None, which is exactly the template path
    these tests pin (the live lane is test_llm.py's one opt-in test)."""
    monkeypatch.setenv('ROBOT_LLM', '0')


def choice(label, probabilities=None, route='auto', **extra):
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


def confident(intent, probs=None, room=None, obj=None):
    if probs is None:
        runner = 'chat' if intent != 'chat' else 'report'
        probs = {intent: 0.9, runner: 0.05}
    slots = {}
    if room is not None:
        slots['room'] = choice(room, {room: 0.9, 'base': 0.1})
    if obj is not None:
        slots['object'] = choice(obj, {obj: 0.9, 'cup': 0.1})
    return laya_result(choice(intent, probs), **slots)


class FakeAgent(object):
    """Canned Laya stand-in, queued per call (same contract as resolve)."""

    def __init__(self, queue):
        self.queue = list(queue)
        self.calls = []

    def predict(self, text, questions, **kwargs):
        self.calls.append(dict(text=text, questions=questions))
        return copy.deepcopy(self.queue.pop(0))


TABLE_STATE = dict(
    room='kitchen', object_count=2,
    objects=[
        dict(label='apple', possible=['apple'], confidence=0.9,
             position=dict(where='centre', up_down='lower'), source='palette'),
        dict(label='cup', possible=['cup'], confidence=0.9,
             position=dict(where='centre', up_down='upper'), source='palette'),
    ],
    labels=['apple', 'cup'], expected=['apple', 'cup', 'fork', 'plate'],
    missing=[],
    summary='in the kitchen: centre apple, centre cup',
    source='palette', at='2026-12-16T00:00:00',
)

MISSING_STATE = dict(
    TABLE_STATE, missing=['fork'],
    summary=('in the kitchen: centre apple, centre cup; '
             'not seen though expected: fork'))



class FakeExecute(object):
    """Stands in for execute.run(): records the resolved action, returns a
    canned fresh state (or None, to simulate the robot never reporting)."""

    def __init__(self, fresh_state):
        self.fresh_state = fresh_state
        self.calls = []

    def __call__(self, resolved):
        self.calls.append(copy.deepcopy(resolved))
        return copy.deepcopy(self.fresh_state)


# --------------------------------------------------------- proposal scenario

def test_grab_whats_on_the_table_inspects_then_asks_which_object():
    agent = FakeAgent([confident('inspect', room='kitchen')])
    execute = FakeExecute(TABLE_STATE)

    result = loop.step("Grab what's on the table", agent=agent,
                       executor=execute)

    assert result['intent'] == 'inspect'
    assert result['args']['room'] == 'kitchen'
    assert result['command'] == '2'          # room_nav token for kitchen
    assert result['confidence'] == pytest.approx(0.9)
    assert result['margin'] == pytest.approx(0.85)
    assert result['state']['labels'] == ['apple', 'cup']
    # Two objects the user might mean: the loop must not pick one.
    assert result['next'] == 'ask_clarification'

    sentence = loop.reply(result)
    assert 'apple' in sentence
    assert 'cup' in sentence
    assert 'kitchen' in sentence


def test_grab_the_apple_executes_and_reports_verified_grasp():
    # pickup is executable now (capability flipped with grasp.py): the
    # executor runs, a verified grasp comes back stamped, and reply()
    # names what is actually held - and how.
    agent = FakeAgent([confident('pickup', obj='apple')])
    grasped = dict(TABLE_STATE,
                   grasp=dict(ok=True, method='friction', held='apple',
                              reason='', gripper=0.01))
    execute = FakeExecute(grasped)

    result = loop.step('Grab the apple', state=TABLE_STATE, agent=agent,
                       executor=execute)

    assert result['intent'] == 'pickup'
    assert result['args']['object'] == 'apple'
    assert result['unsupported'] is False
    assert result['command'] == 'g:apple'
    assert execute.calls and execute.calls[0]['intent'] == 'pickup'
    assert result['state']['grasp']['held'] == 'apple'
    assert result['next'] == 'done'
    sentence = loop.reply(result)
    assert 'picked up the apple' in sentence
    assert 'friction' in sentence


def test_failed_grasp_is_reported_as_failure_never_success():
    # The forbidden outcome: a silent no-op dressed as "I picked up the
    # apple". A failed grasp (executor None) must be next='error' and the
    # reply must say the grasp failed - with the reason when carried.
    agent = FakeAgent([confident('pickup', obj='apple')])
    execute = FakeExecute(None)

    result = loop.step('Grab the apple', state=TABLE_STATE, agent=agent,
                       executor=execute)

    assert result['intent'] == 'pickup'
    assert result['unsupported'] is False
    assert execute.calls  # the executor really ran (not a refusal)
    assert result['state'] is None
    assert result['next'] == 'error'
    sentence = loop.reply(result)
    assert 'apple' in sentence
    assert 'failed' in sentence
    assert 'picked up' not in sentence.lower().replace('tried to pick up', '')


def test_drop_executes_and_reports_release():
    agent = FakeAgent([confident('drop', obj='cup')])
    dropped = dict(TABLE_STATE,
                   grasp=dict(ok=True, method='none', held='cup',
                              reason='', gripper=1.57))
    execute = FakeExecute(dropped)

    result = loop.step('Drop the cup', state=TABLE_STATE, agent=agent,
                       executor=execute)

    assert result['intent'] == 'drop'
    assert result['unsupported'] is False
    assert result['command'] == 'd:cup'
    assert execute.calls
    assert result['next'] == 'done'
    assert 'dropped the cup' in loop.reply(result)


def test_grasp_only_fresh_state_preserves_prior_labels_for_drop():
    # execute.run() returns {'grasp': {...}} with no scan keys on g:/d:
    # tokens; step() must fold that onto prior_state so the next turn's
    # resolve() still receives candidate object labels for 'drop the cup'.
    grasp_only = dict(grasp=dict(ok=True, method='attach', held='cup',
                                 reason='', gripper=0.03))
    r1 = loop.step('Pick up the cup', state=TABLE_STATE,
                   agent=FakeAgent([confident('pickup', obj='cup')]),
                   executor=FakeExecute(grasp_only))
    assert r1['state']['labels'] == ['apple', 'cup']
    assert r1['state']['grasp']['held'] == 'cup'
    assert loop.reply(r1) == 'I picked up the cup (held by attach lock).'

    drop_agent = FakeAgent([confident('drop', obj='cup')])
    drop_exec = FakeExecute(dict(grasp=dict(ok=True, method='none',
                                            held='cup', reason='',
                                            gripper=1.57)))
    r2 = loop.step('Drop the cup', state=r1['state'], agent=drop_agent,
                   executor=drop_exec)
    assert 'object' in drop_agent.calls[0]['questions']
    assert r2['command'] == 'd:cup'
    assert loop.reply(r2) == 'I dropped the cup.'


# ------------------------------------------------------------------- failures

def test_failed_step_reports_error_not_success():
    agent = FakeAgent([confident('inspect', room='kitchen')])
    execute = FakeExecute(None)  # robot never came back with a state

    result = loop.step("what's on the table", agent=agent, executor=execute)

    assert result['state'] is None
    assert result['next'] == 'error'
    sentence = loop.reply(result)
    assert 'could not' in sentence or 'failed' in sentence
    # A failure must not borrow last turn's cheerful summary.
    done = loop.reply(dict(result, state=TABLE_STATE, next='done'))
    assert sentence != done
    assert 'apple' not in sentence
    assert 'kitchen' not in sentence


def test_reply_uses_the_states_room_and_missing_items():
    agent = FakeAgent([confident('inspect', room='kitchen')])
    result = loop.step("what's on the table", agent=agent,
                       executor=FakeExecute(MISSING_STATE))

    assert result['next'] == 'ask_clarification'
    sentence = loop.reply(result)
    assert 'kitchen' in sentence
    assert 'fork' in sentence
    assert 'not seen' in sentence


def test_missing_with_nothing_seen_says_look_again_not_done():
    empty = dict(TABLE_STATE, objects=[], object_count=0, labels=[],
                 missing=['fork'],
                 summary='no objects recognised in the kitchen; '
                         'not seen though expected: fork')
    result = loop.step("what's on the table",
                       agent=FakeAgent([confident('inspect', room='kitchen')]),
                       executor=FakeExecute(empty))
    assert result['next'] == 'inspect'
    assert result['next'] != 'done'


def test_review_route_never_executes_and_next_is_ask_clarification():
    probs = {'inspect': 0.4, 'navigate': 0.35}
    canned = laya_result(choice('inspect', probs, route='review'))
    execute = FakeExecute(TABLE_STATE)

    result = loop.step('go look over there', agent=FakeAgent([canned]),
                       executor=execute)

    assert result['intent'] == 'ask_clarification'
    assert result['route'] == 'review'
    assert result['next'] == 'ask_clarification'
    assert execute.calls == []  # the robot was never told to move


def test_terminal_intent_keeps_prior_state_and_is_done():
    execute = FakeExecute(TABLE_STATE)
    result = loop.step('tell me what you saw', state=TABLE_STATE,
                       agent=FakeAgent([confident('report')]),
                       executor=execute)
    assert result['intent'] == 'report'
    assert result['state'] == TABLE_STATE
    assert result['next'] == 'done'
    assert execute.calls == []
    assert 'kitchen' in loop.reply(result)


def test_clean_single_object_inspect_is_done():
    one = dict(TABLE_STATE, objects=TABLE_STATE['objects'][:1],
               object_count=1, labels=['apple'], expected=['apple'],
               summary='in the kitchen: centre apple')
    result = loop.step("what's on the table",
                       agent=FakeAgent([confident('inspect', room='kitchen')]),
                       executor=FakeExecute(one))
    assert result['next'] == 'done'


# ------------------------------------------------------------------ Qwen seam

def test_generate_is_the_qwen_seam_and_none_means_template(monkeypatch):
    # New contract (was: unfilled hook returning None): _generate delegates
    # to llm.generate_sentence, and None still means reply() templates.
    # The autouse fixture has the lane off, so this stays offline.
    import llm
    assert loop._generate('anything at all') is None
    assert llm.enabled() is False

    # With the lane on, _generate really is llm.generate_sentence - no
    # second copy of the logic lives in loop.py.
    monkeypatch.setenv('ROBOT_LLM', '1')
    seen = []
    monkeypatch.setattr(llm, 'generate_sentence',
                        lambda prompt: seen.append(prompt) or 'Generated.')
    assert loop._generate('the state') == 'Generated.'
    assert seen == ['the state']

    # reply() prefers generated prose when the lane answers...
    result = loop.step("what's on the table",
                       agent=FakeAgent([confident('inspect', room='kitchen')]),
                       executor=FakeExecute(TABLE_STATE))
    assert loop.reply(result) == 'Generated.'
    # ...and falls back to the deterministic template when it returns None
    # (lane down is the normal case, not an error).
    monkeypatch.setattr(llm, 'generate_sentence', lambda prompt: None)
    template = loop.reply(result)
    assert 'apple' in template and 'cup' in template and 'kitchen' in template
    assert loop.reply(result) == template  # deterministic on the fallback


def _fake_transport(content, record=None):
    """Fake ollama at llm.py's transport seam: records the request body
    reply() actually sent, replies with canned ``content``."""
    def _transport(url, body, timeout_s):
        if record is not None:
            record.update(url=url, timeout_s=timeout_s,
                          payload=json.loads(body))
        return json.dumps(dict(
            message=dict(role='assistant', content=content),
            done=True)).encode('utf-8')
    return _transport


def _reply_with_fake_qwen(monkeypatch, state, content, record=None):
    """loop.reply() over ``state`` with the real llm.generate_sentence on a
    fake transport (no server, no stubbed _generate): the request-body and
    final-sentence assertions below pin the actual seam."""
    import llm
    monkeypatch.setenv('ROBOT_LLM', '1')
    monkeypatch.setattr(llm, '_default_transport',
                        _fake_transport(content, record))
    result = dict(state=state, next='done', executed=False,
                  unsupported=False)
    return loop.reply(result)


def test_reply_sends_exactly_one_instruction_prefix(monkeypatch):
    # Regression pin for the double-prefix bug, asserted on the request body
    # the fake transport receives (not the output string): loop.reply() used
    # to add 'Say, in one sentence...' AND llm.py added it again. llm.py owns
    # the instruction; reply() must hand it the bare state text.
    record = {}
    sentence = _reply_with_fake_qwen(
        monkeypatch, copy.deepcopy(TABLE_STATE),
        'In the kitchen there is an apple and a cup.', record)
    assert sentence == 'In the kitchen there is an apple and a cup.'
    user = [m['content'] for m in record['payload']['messages']
            if m['role'] == 'user'][0]
    assert user.count('Say, in one sentence') == 1
    assert user.endswith(TABLE_STATE['summary'])


def test_reply_generated_prose_keeps_the_missing_caveat(monkeypatch):
    # The honesty feature: a state with non-empty missing must yield a
    # sentence that still communicates the absence, even when the model
    # words only what was seen. The caveat is appended deterministically
    # by reply(), not left to the 1.7b (measured: it drops or inverts it).
    sentence = _reply_with_fake_qwen(
        monkeypatch, copy.deepcopy(MISSING_STATE),
        'In the kitchen there is an apple and a cup.')
    assert sentence == ('In the kitchen there is an apple and a cup, '
                        'but fork was not seen though expected.')
    assert 'not seen' in sentence and 'fork' in sentence


def test_reply_missing_is_not_presented_as_present(monkeypatch):
    # The measured failure modes, both pinned here: (1) handed the full
    # summary the 1.7b either parrots the raw 'not seen though expected'
    # tail or silently drops it - reply() strips any model-worded caveat
    # and appends its own exactly once, so the missing item is named only
    # negated, never doubled and never presented as seen by the caveat;
    # (2) when the model omits the caveat entirely, reply() still appends.
    echoed = _reply_with_fake_qwen(
        monkeypatch, copy.deepcopy(MISSING_STATE),
        'In the kitchen there is an apple and a cup; '
        'not seen though expected: fork.')
    assert echoed == ('In the kitchen there is an apple and a cup, '
                      'but fork was not seen though expected.')
    assert echoed.count('fork') == 1 and 'not seen though expected' in echoed

    worded = _reply_with_fake_qwen(
        monkeypatch, copy.deepcopy(MISSING_STATE),
        'In the kitchen there is an apple and a cup, but fork was not '
        'seen though expected.')
    assert worded == echoed

    omitted = _reply_with_fake_qwen(
        monkeypatch, copy.deepcopy(MISSING_STATE),
        'The robot sees an apple and a cup in the kitchen.')
    assert omitted == ('The robot sees an apple and a cup in the kitchen, '
                       'but fork was not seen though expected.')
    assert omitted.count('fork') == 1 and 'not seen' in omitted


def test_reply_caveat_mentions_every_missing_item_once(monkeypatch):
    state = dict(copy.deepcopy(MISSING_STATE), missing=['fork', 'plate'])
    sentence = _reply_with_fake_qwen(
        monkeypatch, state, 'In the kitchen there is an apple and a cup.')
    assert ('but fork and plate was not seen though expected'
            in sentence)
    assert sentence.count('fork') == 1 and sentence.count('plate') == 1


def test_prose_lane_never_masks_errors_grasp_stop_chat_or_empty_state(
        monkeypatch):
    import llm
    monkeypatch.setenv('ROBOT_LLM', '1')
    monkeypatch.setattr(llm, 'generate_sentence',
                        lambda prompt: 'Nothing is seen.')

    failed_grasp = dict(intent='pickup', args={'object': 'apple'},
                        state=None, next='error', executed=True,
                        reason='no slab-clear stance')
    assert 'tried to pick up the apple' in loop.reply(failed_grasp)
    assert 'no slab-clear stance' in loop.reply(failed_grasp)

    ok_grasp = dict(intent='pickup', args={'object': 'cup'},
                    state=dict(TABLE_STATE,
                               grasp=dict(ok=True, held='cup',
                                          method='attach')),
                    next='done', executed=True)
    assert loop.reply(ok_grasp) == 'I picked up the cup (held by attach lock).'

    ok_drop = dict(intent='drop', args={'object': 'cup'},
                   state=dict(TABLE_STATE,
                              grasp=dict(ok=True, held='cup', method='none')),
                   next='done', executed=True)
    assert loop.reply(ok_drop) == 'I dropped the cup.'

    assert loop.reply(dict(intent='stop', state=TABLE_STATE,
                           next='done', executed=False)) == 'Stopping.'
    assert 'Hello' in loop.reply(dict(intent='chat', state=None,
                                      next='done', executed=False))
    assert 'not sure' in loop.reply(dict(intent='ask_clarification',
                                         state=None, next='ask_clarification',
                                         executed=False))


def test_clarification_never_words_intent_candidates_as_seen_objects():
    # Measured on the real resolver: "what is cooking?" abstains to
    # ask_clarification with all eight intents in ``candidates``. Wording
    # those as objects produced "I found ask_clarification, chat, inspect,
    # report, stop, drop, navigate and pickup in view" on a turn that never
    # scanned anything. Candidates are intents; only state labels are objects.
    result = dict(
        intent='ask_clarification', args={}, state=None,
        next='ask_clarification', executed=False,
        candidates=[dict(intent=n, probability=p) for n, p in
                    (('ask_clarification', 0.4769), ('chat', 0.3489),
                     ('inspect', 0.0781), ('report', 0.0458))])
    sentence = loop.reply(result)
    assert sentence == ('I am not sure what you meant - '
                        'could you say that again?')
    assert 'ask_clarification' not in sentence and 'inspect' not in sentence


# ---------------------------------------------- failure reason + self-location


def test_failed_look_names_the_executor_reason_when_there_is_one():
    # step() puts execute.run's last_error into result['reason']
    # (loop.py: result['reason'] = reason or executor.last_error). reply() used
    # to drop it for every failure except a grasp - so a dead sim read as a
    # "could not get a fresh look" vision failure. With a reason it is named
    # in the sentence, in the same style as the grasp branch.
    agent = FakeAgent([confident('inspect', room='kitchen')])
    execute = FakeExecute(None)
    execute.last_error = ('sim not running (no /depth_cam/depth_cam in the '
                          'container; start it with ./sim/run.sh)')

    result = loop.step("what's on the table", agent=agent, executor=execute)

    assert result['next'] == 'error'
    assert result['reason'] == execute.last_error
    sentence = loop.reply(result)
    assert 'could not get a fresh look' in sentence
    assert 'sim not running' in sentence
    assert sentence.endswith('so I cannot tell what is there right now.')
    assert 'apple' not in sentence and 'kitchen' not in sentence


def test_failed_look_with_no_reason_keeps_the_plain_sentence():
    # No reason -> no invented cause: the sentence is exactly the one that
    # shipped before the reason was threaded through.
    result = dict(intent='inspect', args={'room': 'kitchen'}, state=None,
                  next='error', executed=True, reason=None)
    assert loop.reply(result) == (
        'I could not get a fresh look from the robot, so I cannot tell what '
        'is there right now.')


def test_failed_look_with_empty_reason_keeps_the_plain_sentence():
    result = dict(intent='inspect', args={'room': 'kitchen'}, state=None,
                  next='error', executed=True, reason='')
    assert loop.reply(result) == (
        'I could not get a fresh look from the robot, so I cannot tell what '
        'is there right now.')


def test_prose_lane_does_not_swallow_the_generic_failure_reason(
        monkeypatch):
    # The reason is a failure report, so the model must not word it away -
    # the same rule as failed_grasp above.
    import llm
    monkeypatch.setenv('ROBOT_LLM', '1')
    monkeypatch.setattr(llm, 'generate_sentence',
                        lambda prompt: 'Nothing is seen.')
    result = dict(intent='inspect', args={'room': 'kitchen'}, state=None,
                  next='error', executed=True,
                  reason='scan timed out after 30s')
    sentence = loop.reply(result)
    assert 'scan timed out after 30s' in sentence
    assert 'Nothing is seen' not in sentence


def test_self_location_question_answers_without_driving_or_scanning():
    # "where are you right now?" used to resolve to inspect/living/'3' - a
    # drive and a scan for a question about the robot's own location, which
    # the state cannot answer (no pose; room is only the last scan). Now it
    # is terminal: the executor is never called, and reply() answers from the
    # prior state's room and says it has no pose to report.
    agent = FakeAgent([confident('inspect', room='kitchen')])
    execute = FakeExecute(None)

    result = loop.step('where are you right now?', state=TABLE_STATE,
                       agent=agent, executor=execute)

    assert result['intent'] == 'report'
    assert result['args']['task'] == 'self_location'
    assert result['command'] is None
    assert result['executed'] is False
    assert result['next'] == 'done'
    assert execute.calls == []          # no drive, no scan
    assert agent.calls == []            # the model was not consulted

    sentence = loop.reply(result)
    assert 'kitchen' in sentence
    assert 'no pose' in sentence
    assert 'fresh look' not in sentence
    assert 'apple' not in sentence


def test_self_location_without_prior_state_says_it_has_no_position():
    result = loop.step('where are you?', state=None,
                       agent=FakeAgent([confident('inspect')]),
                       executor=FakeExecute(None))
    assert result['intent'] == 'report'
    assert result['next'] == 'done'
    sentence = loop.reply(result)
    assert 'cannot report my own position' in sentence
    assert 'no pose' in sentence
