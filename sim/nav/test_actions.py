"""Checks the action vocabulary and the Laya decision glue.

Run without a model or a GPU (the decision tests use a stub agent):

    python3 sim/nav/test_actions.py

Two things are pinned here, both of which fail quietly if left alone:

* the vocabulary stays *usable* - descriptions short enough for Laya's option
  budget, every label reachable, every slot the executor needs present;
* the gate that decides whether a label may be executed refuses anything the
  engine is not sure about, and never turns "unsure" into a confident guess.
  That second one is the safety property: a wrong ``inspect`` drives the robot
  somewhere, so these tests are as much about the refusals as the answers.
"""

import os
import sys
import types
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import actions  # noqa: E402
import decide  # noqa: E402


class TestVocabulary(unittest.TestCase):
    def test_proposal_actions_are_present(self):
        # The eight actions from Docs/Proposal.md, split the way the proposal
        # splits them. Renaming one is a change to the contract with the
        # robot, not a refactor.
        for name in ('inspect', 'navigate', 'pickup', 'drop'):
            self.assertIn(name, actions.ACTIONS)
            self.assertFalse(actions.is_terminal(name))
        for name in ('report', 'ask_clarification', 'chat', 'stop'):
            self.assertIn(name, actions.ACTIONS)
            self.assertTrue(actions.is_terminal(name))

    def test_descriptions_fit_the_option_budget(self):
        # Laya shares head_max_len (192 tokens) across every option; long
        # descriptions starve the state, and enough of them collapse options
        # onto one token span, which makes an action unreachable. Characters
        # are a proxy for tokens, but a conservative one.
        for name, spec in actions.ACTIONS.items():
            with self.subTest(action=name):
                self.assertLessEqual(len(spec['what']),
                                     actions.MAX_OPTION_CHARS)

    def test_every_action_is_reachable(self):
        q = actions.action_question()
        self.assertEqual(sorted(q['criteria']), sorted(actions.ACTIONS))
        self.assertEqual(q['type'], 'choice')
        self.assertTrue(q['instructions'])

    def test_unavailable_actions_are_marked_not_hidden(self):
        # Every proposal action is executable in this stack now: pickup/drop
        # flipped to 'sim' when grasp.py landed (capability 'none' means
        # "no executor exists at all", never "not implemented yet"). A
        # per-run grasp failure is reported as a failure by the executor,
        # not by flipping capability back.
        self.assertTrue(actions.available('pickup'))
        self.assertTrue(actions.available('drop'))
        self.assertTrue(actions.available('inspect'))
        self.assertTrue(actions.available('navigate'))

    def test_room_slots_match_the_navigable_stops(self):
        import waypoints as wp
        self.assertEqual(sorted(actions.ROOM_SLOTS), sorted(wp.STOPS))

    def test_room_slot_only_offered_where_it_is_used(self):
        for name, spec in actions.ACTIONS.items():
            with self.subTest(action=name):
                qs = actions.slot_questions(name)
                self.assertEqual('room' in qs, 'room' in spec['args'])


class TestObjectSlot(unittest.TestCase):
    def test_object_slot_uses_only_detected_labels(self):
        qs = actions.slot_questions('pickup', ['apple', 'cup'])
        self.assertEqual(sorted(qs['object']['criteria']), ['apple', 'cup'])

    def test_object_slot_is_omitted_without_a_real_choice(self):
        # One candidate is not a question, and inventing options would invite
        # a confident guess over things that are not there.
        for labels in ([], ['apple'], [None]):
            with self.subTest(labels=labels):
                self.assertNotIn('object',
                                 actions.slot_questions('pickup', labels))

    def test_pickup_has_no_room_slot(self):
        qs = actions.slot_questions('pickup', ['apple', 'cup'])
        self.assertNotIn('room', qs)

    def test_unknown_action_is_a_keyerror(self):
        with self.assertRaises(KeyError):
            actions.slot_questions('fly')


class TestExecutorSeam(unittest.TestCase):
    def test_room_actions_map_onto_room_nav_keys(self):
        self.assertEqual(actions.to_command('inspect',
                                            {'room': 'kitchen'}), '2')
        self.assertEqual(actions.to_command('inspect', {'room': 'base'}), '1')
        self.assertEqual(actions.to_command('inspect',
                                            {'room': 'living'}), '3')

    def test_room_action_without_a_room_has_no_command(self):
        self.assertIsNone(actions.to_command('inspect', {}))
        self.assertIsNone(actions.to_command('inspect', {'room': 'attic'}))

    def test_grasp_actions_map_onto_grasp_tokens(self):
        # pickup/drop are real tokens now (room_nav g:/d: -> grasp.py),
        # not None. Without an object there is nothing to grasp, so None.
        self.assertEqual(actions.to_command('pickup', {'object': 'apple'}),
                         'g:apple')
        self.assertEqual(actions.to_command('drop', {'object': 'cup'}),
                         'd:cup')
        self.assertEqual(actions.request_token('pickup', {'object': 'cup'}),
                         'g:cup')
        self.assertIsNone(actions.to_command('pickup', {}))
        self.assertIsNone(actions.to_command('drop', {'object': None}))

    def test_conversational_actions_have_no_keypress(self):
        # These belong to the LLM lane; the executor must not invent a drive
        # command for them.
        for name in ('report', 'chat', 'ask_clarification', 'stop'):
            with self.subTest(action=name):
                self.assertIsNone(actions.to_command(name,
                                                     {'room': 'kitchen'}))


class StubAgent(object):
    """A Laya stand-in: returns a canned payload, records what it was asked.

    The gate logic is what these tests are about, and loading real weights to
    exercise it would make the suite slow and machine-dependent.
    """

    def __init__(self, answers, usage=None):
        self.answers = answers
        self.usage = usage or {}
        self.calls = []

    def predict(self, text, questions, min_confidence=None):
        self.calls.append(dict(text=text, questions=questions,
                               min_confidence=min_confidence))
        return dict(answers=self.answers, usage=self.usage, model='stub')


def _choice(label, conf=0.9, **extra):
    ans = dict(type='choice', choice=label, answer_confidence=conf,
               confidence=0.5, abstention='passed')
    ans.update(extra)
    return ans


class TestGate(unittest.TestCase):
    def test_confident_singleton_is_accepted(self):
        self.assertTrue(decide._accepted(_choice('inspect', 0.9)))

    def test_abstention_refuses(self):
        self.assertFalse(decide._accepted(
            _choice('inspect', 0.9, abstention='abstained')))

    def test_unevaluated_refuses(self):
        # "The gate ran and could not decide" is not a pass.
        self.assertFalse(decide._accepted(
            _choice('inspect', 0.9, abstention='unevaluated')))

    def test_vega_route_review_refuses(self):
        self.assertFalse(decide._accepted(
            _choice('inspect', 0.9, route='review')))

    def test_vega_abstain_refuses(self):
        self.assertFalse(decide._accepted(
            _choice('inspect', 0.9, abstain=True)))

    def test_wide_conformal_set_refuses(self):
        # A set of two or more means the input really is ambiguous, whatever
        # the top probability says.
        self.assertFalse(decide._accepted(
            _choice('inspect', 0.99, prediction_set=['inspect', 'pickup'])))
        self.assertTrue(decide._accepted(
            _choice('inspect', 0.99, prediction_set=['inspect'])))

    def test_low_confidence_refuses(self):
        self.assertFalse(decide._accepted(
            _choice('inspect', decide.MIN_CONFIDENCE - 0.01)))

    def test_entropy_confidence_is_ignored(self):
        # `confidence` is normalized entropy and is explicitly not calibrated;
        # only `answer_confidence` may gate. Low entropy with a high
        # answer_confidence still passes.
        ans = _choice('inspect', 0.95)
        ans['confidence'] = 0.01
        self.assertTrue(decide._accepted(ans))

    def test_missing_answer_refuses(self):
        self.assertFalse(decide._accepted(None))


class TestDecide(unittest.TestCase):
    def test_confident_action_runs_with_its_slots(self):
        agent = StubAgent({'action': _choice('inspect', 0.9),
                           'room': _choice('kitchen', 0.9)})
        out = decide.decide(agent, {'room': 'base'}, 'look at the kitchen',
                            candidate_labels=['apple'])
        self.assertTrue(out['accepted'])
        self.assertEqual(out['action'], 'inspect')
        self.assertEqual(out['slots']['room'], 'kitchen')
        self.assertEqual(out['command'], '2')
        # Two calls: the action, then only the slots it needs.
        self.assertEqual(len(agent.calls), 2)
        self.assertEqual(sorted(agent.calls[0]['questions']),
                         sorted(actions.questions(['apple'])))
        self.assertEqual(sorted(agent.calls[1]['questions']), ['room'])

    def test_the_gate_is_passed_to_the_model(self):
        agent = StubAgent({'action': _choice('report', 0.9)})
        decide.decide(agent, {'room': 'base'}, 'what do you see')
        self.assertEqual(agent.calls[0]['min_confidence'],
                         decide.MIN_CONFIDENCE)

    def test_unsure_decision_is_not_executed(self):
        agent = StubAgent({'action': _choice('inspect', 0.2,
                                             abstention='abstained')})
        out = decide.decide(agent, {'room': 'base'}, 'grab something')
        self.assertFalse(out['accepted'])
        self.assertNotIn('command', out)
        self.assertIn('abstained', out['reason'])
        # Slots are not even asked for a decision we will not execute.
        self.assertEqual(len(agent.calls), 1)

    def test_pickup_is_accepted_now_that_grasp_has_an_executor(self):
        # pickup flipped to capability 'sim' when grasp.py landed. A
        # confident pickup with an object slot is accepted with its g:
        # token; a per-run failure is the executor's to report, not this
        # gate's. (Decide asks slots in a second call, as for inspect.)
        agent = StubAgent({'action': _choice('pickup', 0.9),
                           'object': _choice('apple', 0.9)})
        out = decide.decide(agent, {'room': 'kitchen'}, 'grab the apple',
                            candidate_labels=['apple', 'cup'])
        self.assertTrue(out['accepted'])
        self.assertEqual(out['action'], 'pickup')
        self.assertEqual(out['command'], 'g:apple')

    def test_room_action_without_a_room_is_not_executed(self):
        # The room slot came back empty, so there is nowhere to drive.
        agent = StubAgent({'action': _choice('inspect', 0.9)})
        out = decide.decide(agent, {'room': 'base'}, 'go look')
        self.assertFalse(out['accepted'])
        self.assertIn('no room', out['reason'])

    def test_out_of_vocabulary_label_is_refused(self):
        agent = StubAgent({'action': _choice('fly', 0.99)})
        out = decide.decide(agent, {'room': 'base'}, 'fly away')
        self.assertFalse(out['accepted'])
        self.assertIsNone(out['action'])
        self.assertIn('not in the vocabulary', out['reason'])

    def test_missing_answer_is_refused(self):
        agent = StubAgent({})
        out = decide.decide(agent, {'room': 'base'}, 'hello')
        self.assertFalse(out['accepted'])
        self.assertIn('no answer', out['reason'])

    def test_collapsed_options_are_surfaced(self):
        # Laya reports an option collapse in usage["options"]. For a fixed
        # vocabulary that silently makes an action unreachable, so it has to
        # be visible.
        agent = StubAgent({'action': _choice('inspect', 0.9)},
                          usage={'options': {'total': 8, 'options_distinct': 6,
                                             'tokens_per_option': 2}})
        with self.assertWarns(RuntimeWarning):
            decide.decide(agent, {'room': 'base'}, 'go look')


class TestTypedSentence(unittest.TestCase):
    def test_request_comes_before_state(self):
        text = decide.typed_sentence(
            {'room': 'kitchen', 'objects': [], 'missing': [], 'labels': [],
             'summary': 'in the kitchen'}, 'what is cooking?')
        self.assertLess(text.index('what is cooking?'),
                        text.index('in the kitchen'))

    def test_empty_inputs_still_produce_text(self):
        self.assertTrue(decide.typed_sentence(None, None).strip())

    def test_a_string_state_is_passed_through(self):
        self.assertIn('cup', decide.typed_sentence('a cup on the table'))

    def test_render_agrees_without_the_state_import(self):
        # The latent bug: _render preferred state.prompt() and fell back
        # to summary only when `import state` raised (no cv2), so the
        # text Laya read depended on the host. Pin both worlds equal:
        # once with `state` importable, once with the import blocked.
        st = {'room': 'kitchen', 'objects': [], 'missing': [], 'labels': [],
              'summary': 'in the kitchen'}
        with_state = decide.typed_sentence(dict(st), 'what is cooking?')
        missing = object()
        saved = sys.modules.get('state', missing)
        sys.modules['state'] = None  # `import state` now raises ImportError
        try:
            without_state = decide.typed_sentence(dict(st),
                                                  'what is cooking?')
        finally:
            if saved is missing:
                sys.modules.pop('state', None)
            else:
                sys.modules['state'] = saved
        self.assertEqual(with_state, without_state)
        self.assertIn('in the kitchen', with_state)

    def test_render_error_is_not_swallowed(self):
        # Only the import failure is tolerated; a prompt() that raises
        # on a build-shaped dict must surface, not degrade silently
        # to different prose (the old bare-Exception fallback did).
        fake = types.ModuleType('state')

        def boom(state):
            raise RuntimeError('bad state')

        fake.prompt = boom
        missing = object()
        saved = sys.modules.get('state', missing)
        sys.modules['state'] = fake
        try:
            with self.assertRaises(RuntimeError):
                decide._render({'room': 'kitchen', 'objects': []})
        finally:
            if saved is missing:
                sys.modules.pop('state', None)
            else:
                sys.modules['state'] = saved

if __name__ == '__main__':
    unittest.main()