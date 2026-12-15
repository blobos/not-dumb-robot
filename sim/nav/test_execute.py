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
            return _proc(argv, 0, stdout=json.dumps(STATE))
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

