"""Static guards on sim/demo.sh: no teleport, no grasp, seven steps, 16 [PASS].

Run offline, no sim, no checkpoint, no torch:

    python3 -m pytest sim/nav/test_demo_script.py -v

These pin the presenter-visible contract that the demo pass settled: the demo
never teleports the robot (grasping is what teleported it - the base stance
`grasp.py:236` `teleport`, the attach lock's per-move `set_pose`, the drop
`_DROP_SAFE_POSE`), offers no grasp token, has seven steps with flash off the
default path (reachable through the `f` prompt key), and its `--verify`
asserts exactly 16 [PASS] lines.

A grep-based check is deliberate: the grep is the failure condition. If a
`set_pose`, a `teleport(`, `_DROP_SAFE_POSE`, a `g:`/`d:` token or a `pick up`
turn comes back into the demo path, this file fails.
"""

import os
import re

import pytest

REPO = os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))))
DEMO = os.path.join(REPO, 'sim', 'demo.sh')


@pytest.fixture(scope='module')
def demo():
    with open(DEMO, encoding='utf-8') as fh:
        return fh.read()


def _code_lines(text):
    """Non-comment, non-blank lines: the part bash would actually run."""
    return [ln for ln in text.splitlines()
            if ln.strip() and not ln.strip().startswith('#')]


# ------------------------------------------------------------------ teleport
FORBIDDEN_TELEPORT = ('set_pose', 'teleport(', '_DROP_SAFE_POSE')


def test_demo_never_teleports_the_robot(demo):
    """No set_pose / teleport( / _DROP_SAFE_POSE on any code line."""
    for token in FORBIDDEN_TELEPORT:
        hits = [ln for ln in _code_lines(demo) if token in ln]
        assert hits == [], ('demo.sh would teleport the robot again via %r: %s'
                            % (token, hits))


def test_demo_has_no_pose_resync_block(demo):
    """The grasp-era Gazebo->odom resync (itself a set_pose) is gone."""
    assert 'resync_pose' not in demo
    assert 'nav_msgs.msg import Odometry' not in demo


def test_no_grasp_turn_in_the_repl_script(demo):
    """The stage-5 REPL script: navigate, report, then the indirect question.

    No pickup/drop turn. The third turn is the indirect question the demo
    never spells out as a kitchen request: "what's for dinner?". It resolves
    to inspect/kitchen (token 2) only because turn 1 left a kitchen state -
    cold, the same sentence asks the user to repeat it.
    """
    m = re.search(r"REPL_SCRIPT=\"\$\(cat <<'EOF'\n(.*?)\nEOF", demo, re.S)
    assert m, 'could not find the scripted REPL block'
    turns = [t.strip() for t in m.group(1).splitlines() if t.strip()]
    assert turns == ['go to the kitchen', 'tell me what the camera saw',
                     "what's for dinner?"]
    assert 'kitchen' not in turns[-1].lower(), (
        'the last turn must stay indirect: it must not name the room')
    joined = ' '.join(turns).lower()
    assert 'pick up' not in joined and 'drop' not in joined


def test_no_grasp_token_advertised_by_a_demo_prompt(demo):
    """No g:<object>/d:<object> in any prompt/expect_box text of the demo."""
    for token in ('g:cup', 'd:cup'):
        assert token not in demo, (
            'demo.sh advertises the grasp token %r again' % token)
    # the stage-3 room-menu hint lists what the menu accepts; g:/d: must not
    # be in it (room_nav's own menu keeps its g:/d: - that is the tool).
    for ln in _code_lines(demo):
        if 'room_nav menu' in ln and ('g:' in ln or 'd:' in ln):
            pytest.fail('demo.sh room-menu hint offers a grasp key: %r' % ln)


# ---------------------------------------------------------------- numbering

def test_seven_steps_and_no_old_eight_numbering(demo):
    assert re.search(r'STEP_TITLES=\(', demo)
    assert 'N_STEPS=${#STEP_TITLES[@]}' in demo
    assert len(re.findall(r'^\s*"[^"]+"\s*$', demo, re.M)) >= 7  # titles seen
    assert not re.search(r'\bSTEP\s+\d/8\b', demo)
    assert not re.search(r'\[SKIP\] \d/8', demo)
    for bad in ('1/8', '2/8', '3/8', '4/8', '5/8', '6/8', '7/8', '8/8'):
        assert bad not in demo, 'old numbering %r is back' % bad


def test_no_flash_stage_in_the_default_sequence(demo):
    """Flash is not a stage; it is the `f` prompt key + a helper only."""
    assert 'Flash & Hardware Indicator LED' not in demo
    # the two flash assertions moved out of --verify
    assert "reports 'sim flash reaches pixels: no' honestly" not in demo
    assert 'in-container flash toggle' not in demo
    # but the flash lane is still reachable from the prompt
    assert 'run_flash_pair' in demo
    assert 'flash.py' in demo and 'nav f' in demo


# -------------------------------------------------------------------- keys
def test_prompt_offers_the_new_keys(demo):
    for needle in ('[1-7] jump', '[?] list', '[f] flash',
                   '[s] skip', '[q] quit'):
        assert needle in demo, 'prompt lost %r' % needle
    assert 'GOTO="$key"' in demo
    assert '[JUMP] step %s -> step %s' in demo
    assert '[CANCELLED] %s' in demo
    assert 'demo_on_sigint' in demo and 'CHILD_PGID' in demo


def test_verify_assert_count_is_16(demo):
    """--verify must print 16 [PASS] lines: 9 run_checked + 7 direct checks.

    `run_checked` prints its own [PASS] (through run_step -> check_contains,
    the one indented 4 spaces inside the helper). The other seven are the
    geometry check in stage 1, then four stage-5 REPL checks (kitchen, apple,
    and the two on the last turn's reply: 'in the kitchen' and 'which one did
    you mean?') and the two stage-6 voice checks, all indented 8 in the
    AUTO=1 branches. The count was 14 before the indirect-question card added
    the two last-turn checks.
    """
    n_run_checked = len(re.findall(r'run_checked "', demo))
    n_checks = len(re.findall(r'^        check_contains "', demo, re.M))
    assert n_run_checked == 9, n_run_checked
    assert n_checks == 7, n_checks
    assert n_run_checked + n_checks == 16


def test_demo_prints_the_pane_commands(demo):
    for needle in ('./sim/run.sh', './sim/demo.sh', 'sim/ollama_tee.py',
                   'journalctl -u ollama -f', 'ROBOT_LLM_URL',
                   'ROBOT_LLM_TIMEOUT'):
        assert needle in demo, 'pane block lost %r' % needle
