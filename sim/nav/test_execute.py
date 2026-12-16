"""Executor fail-fast tests: no docker, no sim, no network.

    python3 -m pytest sim/nav/test_execute.py sim/nav/test_actions.py -q

`execute.subprocess.run` is faked so the exact docker argv can be
asserted, including the in-container `timeout -k` wrapper (candidate a,
the orphan bound) and the `ros2 topic info -v` preflight (candidate b).
The HEAD execute.py has no send()/topic-pub: run() launches a one-shot
room_nav.py, so these pin (a) on that scan, the typed timeout/no-
subscriber errors in the preflight helpers, and that run() never
preflights /room_nav/request (its own room_nav.py is the listener).
"""

import json
import os
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import execute  # noqa: E402

RESOLVED = dict(intent='inspect', args=dict(room='kitchen'), command='2',
                unsupported=False)
STATE = dict(room='kitchen', objects=[], labels=['cup'], summary='in kitchen')


def _proc(argv, rc=0, stdout='', stderr=''):
    return subprocess.CompletedProcess(argv, rc, stdout=stdout, stderr=stderr)


def _recorder(scan_rc=0, scan_stdout='', topic_info=None):
    """Fake subprocess.run routing by command content; records calls."""
    calls = []

    def fake(argv, **kw):
        calls.append((list(argv), kw))
        cmd = argv[-1]
        if 'topic info' in cmd:
            return topic_info(argv) if callable(topic_info) else topic_info
        if 'topic list' in cmd:
            return _proc(argv, 0, stdout='/depth_cam/depth_cam\n')
        if 'cat ' in cmd:
            # file-aware: only state files offered via scan_stdout exist,
            # so an expected-but-unwritten scan is a real miss, not STATE.
            import os.path as _p
            base = _p.basename(cmd.rsplit('cat ', 1)[1].strip())
            if ('state_%s.json' % 'kitchen') == base and \
                    'state_kitchen.json' in scan_stdout:
                return _proc(argv, 0, stdout=json.dumps(STATE))
            return _proc(argv, 1, stderr='No such file or directory')
        if 'room_nav.py' in cmd:
            return _proc(argv, scan_rc, stdout=scan_stdout)
        return _proc(argv, 0, stdout='')

    return calls, fake


@pytest.fixture()
def no_pull(monkeypatch):
    monkeypatch.setattr(
        execute, 'sim_running', lambda container=None: True)


# ------------------------------------------------------------ (a) argv shape

def test_pub_command_is_bounded_in_container():
    assert execute.build_pub_command('2') == (
        'timeout -k 2 10 ros2 topic pub --once /room_nav/request '
        "std_msgs/msg/String '{data: \"2\"}'")


def test_run_wraps_scan_in_in_container_timeout(monkeypatch, no_pull):
    calls, fake = _recorder(
        scan_stdout='  state -> /tmp/loop_captures/state_kitchen.json\n')
    monkeypatch.setattr(execute.subprocess, 'run', fake)
    assert execute.run(RESOLVED, timeout=42) == STATE
    scan_cmds = [a[-1] for a, _ in calls if 'room_nav.py' in a[-1]]
    assert len(scan_cmds) == 1
    assert 'timeout -k 2 42 python3 room_nav.py 2' in scan_cmds[0]
    scan_kw = [kw for a, kw in calls if 'room_nav.py' in a[-1]][0]
    assert scan_kw['timeout'] == 42 + execute.KILL_GRACE + execute._HOST_SLACK
    assert execute.run.last_error is None


def test_run_never_preflights_the_request_topic(monkeypatch, no_pull):
    calls, fake = _recorder(
        scan_stdout='  state -> /tmp/loop_captures/state_kitchen.json\n')
    monkeypatch.setattr(execute.subprocess, 'run', fake)
    execute.run(RESOLVED, timeout=5)
    assert all('topic info' not in a[-1] for a, _ in calls)


# ------------------------------------------------------- timeout / failure

def test_run_timeout_124_names_both_causes(monkeypatch, no_pull):
    calls, fake = _recorder(scan_rc=124, scan_stdout='Waiting...\n')
    monkeypatch.setattr(execute.subprocess, 'run', fake)
    assert execute.run(RESOLVED, timeout=7) is None
    err = execute.run.last_error
    assert 'timed out' in err and 'no subscriber' in err
    assert 'slow or hung' in err and 'no orphan' in err


def test_run_scan_failure_records_exit(monkeypatch, no_pull):
    calls, fake = _recorder(scan_rc=3, scan_stdout='boom\n')
    monkeypatch.setattr(execute.subprocess, 'run', fake)
    assert execute.run(RESOLVED, timeout=7) is None
    assert 'exit 3' in execute.run.last_error


def test_docker_exec_host_timeout_is_typed(monkeypatch):
    def slow(argv, **kw):
        raise subprocess.TimeoutExpired(argv, kw.get('timeout'))

    monkeypatch.setattr(execute.subprocess, 'run', slow)
    with pytest.raises(execute.ExecutorTimeoutError):
        execute.docker_exec('c', 'true', timeout=0.01)


def test_run_host_timeout_returns_none_with_bounded_reason(monkeypatch,
                                                           no_pull):
    def fake(argv, **kw):
        if 'room_nav.py' in argv[-1]:
            raise subprocess.TimeoutExpired(argv, kw.get('timeout'))
        if 'topic list' in argv[-1]:
            return _proc(argv, 0, stdout='/depth_cam/depth_cam\n')
        return _proc(argv, 0, stdout='')

    monkeypatch.setattr(execute.subprocess, 'run', fake)
    assert execute.run(RESOLVED, timeout=9) is None
    assert 'bounded in-container' in execute.run.last_error
    assert 'no room_nav.py' in execute.run.last_error


def test_run_without_sim_never_starts_scan(monkeypatch):
    monkeypatch.setattr(execute, 'sim_running', lambda container=None: False)
    calls, fake = _recorder()
    monkeypatch.setattr(execute.subprocess, 'run', fake)
    assert execute.run(RESOLVED) is None
    assert 'sim not running' in execute.run.last_error
    assert all('room_nav.py' not in a[-1] for a, _ in calls)


def test_run_unsupported_and_tokenless_move_nothing(monkeypatch, no_pull):
    calls, fake = _recorder()
    monkeypatch.setattr(execute.subprocess, 'run', fake)
    assert execute.run(dict(RESOLVED, unsupported=True)) is None
    assert execute.run(dict(intent='chat', args={}, command=None)) is None
    assert calls == []



# ------------------------------------------------------------ (b) preflight

UNKNOWN_TOPIC = ("Unknown topic '/room_nav/request'", 1)
INFO_1 = ('Type: std_msgs/msg/String\nPublisher count: 1\n'
          'Subscription count: 1\n', 0)
INFO_2 = ('Type: std_msgs/msg/String\nPublisher count: 1\n'
          'Subscription count: 2\n', 0)


def _info_fake(text, rc):
    def handler(argv):
        return _proc(argv, rc, stdout=text, stderr=text if rc else '')
    return handler


def _raise(exc):
    def raiser(*a, **kw):
        raise exc
    return raiser


def test_subscriber_count_unknown_topic_is_zero(monkeypatch):
    text, rc = UNKNOWN_TOPIC
    calls, fake = _recorder(topic_info=_info_fake(text, rc))
    monkeypatch.setattr(execute.subprocess, 'run', fake)
    assert execute.subscriber_count() == 0
    assert 'timeout -k 2 15 ros2 topic info /room_nav/request -v' in calls[0][0][-1]


def test_subscriber_count_parses_info(monkeypatch):
    for body, want in ((INFO_1, 1), (INFO_2, 2)):
        text, rc = body
        calls, fake = _recorder(topic_info=_info_fake(text, rc))
        monkeypatch.setattr(execute.subprocess, 'run', fake)
        assert execute.subscriber_count() == want


def test_no_subscriber_raises_typed_error_naming_cause(monkeypatch):
    text, rc = UNKNOWN_TOPIC
    calls, fake = _recorder(topic_info=_info_fake(text, rc))
    monkeypatch.setattr(execute.subprocess, 'run', fake)
    with pytest.raises(execute.NoSubscriberError) as ei:
        execute.require_subscriber()
    msg = str(ei.value)
    assert 'nothing is listening' in msg and '0 subscribers' in msg
    assert '/room_nav/request' in msg


def test_missing_and_unparseable_counts_are_unknown_not_zero(monkeypatch):
    calls, fake = _recorder(topic_info=_info_fake('garbage\n', 0))
    monkeypatch.setattr(execute.subprocess, 'run', fake)
    assert execute.subscriber_count() is None
    with pytest.raises(execute.ExecutorTimeoutError) as ei:
        execute.require_subscriber()
    assert 'nothing is listening' in str(ei.value)
    assert 'slow' in str(ei.value)


def test_require_subscriber_returns_count_when_listening(monkeypatch):
    text, rc = INFO_1
    calls, fake = _recorder(topic_info=_info_fake(text, rc))
    monkeypatch.setattr(execute.subprocess, 'run', fake)
    assert execute.require_subscriber() == 1


def test_cli_check_subscriber_no_listener(monkeypatch, capsys):
    monkeypatch.setattr(execute, 'require_subscriber',
                        _raise(execute.NoSubscriberError('nothing is listening')))
    assert execute._main(['--check-subscriber']) == 1
    assert 'nothing is listening' in capsys.readouterr().out


# ---------------------------------------------- multi-scan stops (living)
#
# Docker-free: a tmp_path dir plays the container scratch dir. The fake
# writes state files as the fake scan "visits" each waypoint, so file
# arrival order, late arrival, and timeout salvage are exercised for real.

LIVING = dict(intent='inspect', args=dict(room='living'), command='3',
              unsupported=False)
BASE = dict(intent='inspect', args=dict(room='base'), command='1',
            unsupported=False)
COUCH = dict(room='living', objects=[dict(label='remote')],
             summary='on the couch')
TV = dict(room='living', objects=[dict(label='tv')], summary='at the tv')


def _scratch_fake(tmp_path, scan_rc=0, late_tv=False, couch_only=False,
                  announce=True):
    """Fake subprocess.run backed by real files under tmp_path."""
    calls = []
    tv_reads = {'n': 0}

    def write(name, state):
        (tmp_path / name).write_text(json.dumps(state))

    def fake(argv, **kw):
        calls.append((list(argv), kw))
        cmd = argv[-1]
        if 'topic list' in cmd:
            return _proc(argv, 0, stdout='/depth_cam/depth_cam\n')
        if 'rm -rf' in cmd:
            for p in tmp_path.glob('state_*.json'):
                p.unlink()
            return _proc(argv, 0)
        if 'cat ' in cmd:
            name = os.path.basename(cmd.rsplit('cat ', 1)[1].strip())
            if late_tv and name == 'state_living_tv.json':
                tv_reads['n'] += 1
                if tv_reads['n'] < 3:
                    return _proc(argv, 1, stderr='No such file')
                write(name, TV)
            path = tmp_path / name
            if not path.exists():
                return _proc(argv, 1, stderr='No such file')
            return _proc(argv, 0, stdout=path.read_text())
        if 'room_nav.py' in cmd:
            out = ''
            write('state_living_couch.json', COUCH)
            if announce:
                out += '  state -> /tmp/loop_captures/state_living_couch.json\n'
            if not couch_only:
                if not late_tv:
                    write('state_living_tv.json', TV)
                if announce:
                    out += ('  state -> /tmp/loop_captures/'
                            'state_living_tv.json\n')
            return _proc(argv, scan_rc, stdout=out, stderr='hang\n')
        return _proc(argv, 0)

    return calls, fake


@pytest.fixture()
def scratch(monkeypatch, tmp_path):
    monkeypatch.setattr(execute, 'SCRATCH_DIR', str(tmp_path))
    monkeypatch.setattr(execute, '_STATE_RETRY_SECS', 0)
    monkeypatch.setattr(execute, 'sim_running',
                        lambda container=None: True)


def test_expected_state_names_derived_from_waypoints():
    import waypoints
    assert execute.expected_state_names(LIVING) == [
        'state_%s.json' % k for k in waypoints.routes('living')]
    assert execute.expected_state_names(RESOLVED) == ['state_kitchen.json']
    assert execute.expected_state_names(dict(BASE)) == ['state_base.json']
    # token-only caller: inverted via actions.to_command, no copied table
    assert execute.expected_state_names(
        dict(intent='inspect', args={}, command='3')) == [
            'state_living_couch.json', 'state_living_tv.json']
    # bare 's': no exact expectation exists (see execute docstring)
    assert execute.expected_state_names(
        dict(intent='inspect', args={}, command='s')) == []


def test_living_returns_both_scans_in_scan_order(monkeypatch, scratch,
                                                 tmp_path):
    calls, fake = _scratch_fake(tmp_path)
    monkeypatch.setattr(execute.subprocess, 'run', fake)
    result = execute.run(LIVING, timeout=5)
    assert result['states'] == [COUCH, TV]
    assert result['objects'] == TV['objects']  # bare state is still newest
    assert 'partial' not in result
    assert execute.run.last_error is None


def test_living_second_file_arriving_late_is_collected(
        monkeypatch, scratch, tmp_path):
    calls, fake = _scratch_fake(tmp_path, late_tv=True)
    monkeypatch.setattr(execute.subprocess, 'run', fake)
    result = execute.run(LIVING, timeout=5)
    assert result['states'] == [COUCH, TV]
    assert 'partial' not in result


def test_living_timeout_with_only_first_scan_is_partial(
        monkeypatch, scratch, tmp_path):
    calls, fake = _scratch_fake(tmp_path, scan_rc=124, couch_only=True)
    monkeypatch.setattr(execute.subprocess, 'run', fake)
    result = execute.run(LIVING, timeout=5)
    assert result['states'] == [COUCH]
    assert result['partial'] is True
    assert 'partial' in execute.run.last_error
    assert '1 of 2 scans' in execute.run.last_error
    assert 'timed out' in execute.run.last_error


def test_living_finished_but_second_unreadable_is_partial(
        monkeypatch, scratch, tmp_path):
    calls, fake = _scratch_fake(tmp_path, couch_only=True)
    monkeypatch.setattr(execute.subprocess, 'run', fake)
    result = execute.run(LIVING, timeout=5)
    assert result['states'] == [COUCH]
    assert result['partial'] is True
    assert '1 of 2 scans' in execute.run.last_error


def test_single_scan_tokens_unchanged(monkeypatch, scratch, tmp_path):
    # kitchen (2): bare state exactly as before, no added keys
    calls, fake = _recorder(
        scan_stdout='  state -> /tmp/loop_captures/state_kitchen.json\n')
    monkeypatch.setattr(execute.subprocess, 'run', fake)
    assert execute.run(RESOLVED, timeout=5) == STATE
    assert execute.run.last_error is None
    # base (1): same contract via the tmp scratch fake
    (tmp_path / 'state_base.json').write_text(json.dumps(STATE))

    def fake_base(argv, **kw):
        cmd = argv[-1]
        if 'topic list' in cmd:
            return _proc(argv, 0, stdout='/depth_cam/depth_cam\n')
        if 'cat ' in cmd:
            return _proc(argv, 0,
                         stdout=(tmp_path / 'state_base.json').read_text())
        if 'room_nav.py' in cmd:
            return _proc(argv, 0, stdout=(
                '  state -> /tmp/loop_captures/state_base.json\n'))
        return _proc(argv, 0)

    monkeypatch.setattr(execute.subprocess, 'run', fake_base)
    assert execute.run(BASE, timeout=5) == STATE


def test_loop_accepts_multi_scan_result(monkeypatch, scratch, tmp_path):
    import loop
    calls, fake = _scratch_fake(tmp_path)
    monkeypatch.setattr(execute.subprocess, 'run', fake)
    result = loop.step('look in the living room', executor=execute.run,
                       agent=_FakeAgent())
    assert result['state']['states'] == [COUCH, TV]
    assert result['next'] != 'error'


class _FakeAgent(object):
    """Minimal Laya stand-in (resolve's predict contract): inspect living."""

    def predict(self, text, questions, **kwargs):
        def choice(label, probs):
            return dict(type='choice', choice=label, probabilities=probs,
                        answer_confidence=probs[label], route='auto',
                        prediction_set=[label], abstain=False)

        return dict(
            answers=dict(
                action=choice('inspect', {'inspect': 0.9, 'chat': 0.05}),
                room=choice('living', {'living': 0.9, 'base': 0.1})),
            usage={}, model='fake-laya')



# ------------------------------------------------------------- grasp tokens
#
# Mock-level executor tests (no sim): room_nav's "grasp pickup: {...}" line
# is faked on stdout, and run() must (a) return a grasp-stamped state on a
# verified grasp, (b) return None with last_error on a failed grasp - never
# a success claim - and (c) set last_grasp either way.

GRASP_OK = "{'ok': True, 'method': 'attach', 'reason': '', 'gripper': 0.01, 'held': 'cup', 'object_pose': (-4.62, 0.42, 0.32), 'offset': (0.1, 0.0, -0.05)}"
GRASP_FAIL = "{'ok': False, 'method': 'none', 'reason': 'arm did not reach the grasp pose', 'gripper': 1.57, 'held': None, 'object_pose': None, 'offset': None}"
PICKUP = dict(intent='pickup', args=dict(object='cup'), command='g:cup',
              unsupported=False)


def test_grasp_success_returns_stamped_state(monkeypatch, no_pull):
    calls, fake = _recorder(
        scan_stdout="grasp pickup: %s\n" % GRASP_OK)
    monkeypatch.setattr(execute.subprocess, 'run', fake)
    state = execute.run(PICKUP, timeout=5)
    assert state is not None
    assert state['grasp']['ok'] is True
    assert state['grasp']['method'] == 'attach'
    assert state['grasp']['held'] == 'cup'
    assert execute.run.last_grasp['ok'] is True
    assert execute.run.last_error is None
    scan_cmds = [a[-1] for a, _ in calls if 'room_nav.py' in a[-1]]
    assert scan_cmds and 'g:cup' in scan_cmds[0]


def test_grasp_failure_returns_none_with_reason(monkeypatch, no_pull):
    calls, fake = _recorder(
        scan_stdout="grasp pickup: %s\n" % GRASP_FAIL)
    monkeypatch.setattr(execute.subprocess, 'run', fake)
    assert execute.run(PICKUP, timeout=5) is None
    assert execute.run.last_grasp['ok'] is False
    assert 'grasp failed' in execute.run.last_error
    assert 'arm did not reach' in execute.run.last_error


def test_parse_grasp_tolerates_noise_and_garbage():
    assert execute._parse_grasp('noise\ngrasp pickup: %s\nmore' % GRASP_OK)['ok']
    assert execute._parse_grasp('grasp drop: %s' % GRASP_FAIL)['ok'] is False
    assert execute._parse_grasp('no grasp line here') is None
    assert execute._parse_grasp('grasp pickup: {not a dict') is None
    assert execute._parse_grasp('') is None

