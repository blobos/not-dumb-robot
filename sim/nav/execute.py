"""Run one resolved action on the robot and bring back the fresh state.

This is the ``Robot -> CV -> updated state`` leg of the proposal's
pipeline, as a host-side bridge. ``room_nav.py`` already does exactly the
right three things when driven by a human - navigate to a stop, scan it,
write ``state_<stop>.json`` beside the frame - so there is nothing to
reimplement and, per the task constraints, ``room_nav.py`` is untouched.
This module just drives it the way ``drive.sh`` does (in the container,
with ROS sourced there) and reads the JSON it wrote back on the host.

Boundary contract (what ``loop.step`` depends on, and what tests fake):

    run(resolved: dict) -> dict | None

``resolved`` is ``resolve.resolve()``'s dict. Only an intent carrying a
``command`` token (inspect/navigate to a room, pickup/drop to an object, per
``actions.to_command``) is executed; anything else - no token, or a genuinely
``unsupported`` intent (capability ``'none'``) - returns ``None`` having
moved nothing, which the caller reports honestly rather than papering over.
``None`` likewise means "no fresh state": the sim is not running, the scan
timed out, or room_nav wrote nothing. A caller that gets ``None`` must not
reuse a stale state as if it were new.

Pickup/drop (``g:<object>`` / ``d:<object>`` tokens) run the same one-shot
``room_nav.py`` leg, whose dispatch delegates to ``grasp.py``. The grasp
result is parsed from room_nav's stdout (``grasp pickup: {...}`` line). A
*verified* grasp returns a fresh state stamped ``grasp: {ok, method, held,
...}``; a *failed* grasp returns ``None`` with ``run.last_error`` naming the
failure and ``run.last_grasp`` carrying the parsed dict - the loop reports
it as a failure, never as "I picked up the apple".

Why a fresh container-side ``room_nav.py`` process per action: room_nav's
stdin menu and ``/room_nav/request`` topic both queue commands, but a
one-shot ``room_nav.py <token>`` run is exactly what ``drive.sh nav``
already does, needs no long-lived node to manage, and exits when the scan
is written. The container's checkout is a different tree from this host's
(see drive.sh), so frames/states land in a scratch dir inside the
container and are copied back only for the run that just happened -
identified by an ``mtime`` marker made just before, the same trick
drive.sh uses for proof-frame copy-back.

No ROS is imported here and nothing is sourced on the host: Laya and this
loop live on the PC (Docs/Proposal.md), ROS lives in the container.

Bounded, orphan-free execution (fail fast when nothing is listening):

There is deliberately no ``send()`` / ``ros2 topic pub`` in this version -
the one-shot ``room_nav.py <token>`` above replaced it. The orphan bug that
design had (host ``subprocess.run(timeout=)`` killing only the local
``docker exec`` client while the in-container process survived) applies
here to ``room_nav.py`` itself, so every long-running in-container command
is wrapped in GNU ``timeout -k <kill-after> <secs>`` *inside* the
container: the process cannot outlive its bound even if the host side
dies first. The host timeout is a slightly larger backstop only.
``docker_exec`` surfaces a host timeout as ``ExecutorTimeoutError``
instead of swallowing it into ``None``; ``run()`` keeps its
``dict | None`` contract for ``loop`` but records the reason on
``run.last_error`` so the CLI can say why (naming both likely causes - no
subscriber / slow-or-hung scan - when they cannot be told apart).

For drivers that *do* publish to ``/room_nav/request`` (e.g. the
``send()`` bridge in commit 9a0aff9, not merged here),
``subscriber_count()`` / ``require_subscriber()`` provide the preflight:
``ros2 topic info -v`` parsed for the subscription count, ``0`` for an
unknown topic, ``None`` when the graph cannot be read in time. A
preflight alone races a listener dying between check and publish, which
is why the publish itself still needs the in-container ``timeout``;
``require_subscriber`` raises ``NoSubscriberError`` only on a definite
``0``, and times out naming both possibilities otherwise.
"""

import json
import os
import shutil
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

__all__ = [
    'run', 'sim_running', 'docker_exec', 'expected_state_names',
    'ExecutorError', 'ExecutorTimeoutError', 'NoSubscriberError',
    'DEFAULT_CONTAINER', 'REQUEST_TOPIC', 'DEFAULT_TIMEOUT',
    'build_pub_command', 'subscriber_count', 'require_subscriber',
]

DEFAULT_CONTAINER = 'jetrover_humble_dev'
NAV_DIR = '/root/ros2_ws/src/robot_gazebo/nav'
CAPTURES_DIR = NAV_DIR + '/../captures'
SCRATCH_DIR = '/tmp/loop_captures'
REQUEST_TOPIC = '/room_nav/request'
# One scan can drive a minute or more; room_nav's own timeouts sum to a few
# minutes for the living room's two views. Generous, but finite: a hung
# robot must come back as None, not hang the conversation.
DEFAULT_TIMEOUT = 300
# Publication to a topic with no subscriber blocks forever (ros2 waits for
# a matching subscription); the in-container bound for one publish.
DEFAULT_PUB_TIMEOUT = 10
DEFAULT_PREFLIGHT_TIMEOUT = 15
# GNU timeout sends TERM first, then KILL this many seconds later.
KILL_GRACE = 2
# Host-side backstop: slightly longer than the in-container bound (so the
# container's `timeout` reports first, with its exit code), leaving room
# for `docker exec` startup. Bounds the host even if the container-side
# timeout is missing/hung; the in-container wrapper is the orphan guarantee.
_HOST_SLACK = 15
# A state file can lag its `state ->` stdout line by a beat (flush, container
# fs sync). Bounded retries for a *named, expected* file only - completion is
# still the expected set, never "quiet for N seconds, assume done".
_STATE_RETRIES = 5
_STATE_RETRY_SECS = 0.2

_ROS_SETUP = ('source /opt/ros/humble/setup.bash && '
              'source /root/ros2_ws/install/setup.bash')


class ExecutorError(RuntimeError):
    """The docker-exec bridge failed to carry out a command."""


class ExecutorTimeoutError(ExecutorError):
    """A `docker exec` call exceeded its (host-side backstop) timeout."""


class NoSubscriberError(ExecutorError):
    """Nothing is subscribed to /room_nav/request: a publish would hang."""


def _secs(value):
    """Format a timeout bound for GNU `timeout` (int-like when whole)."""
    value = float(value)
    return str(int(value)) if value == int(value) else repr(value)


def _bounded(command, secs):
    """Wrap *command* in an in-container hard bound."""
    return 'timeout -k %s %s %s' % (_secs(KILL_GRACE), _secs(secs), command)


def build_pub_command(token, secs=DEFAULT_PUB_TIMEOUT):
    """The bounded in-container publish of *token* to /room_nav/request.

    This is the (a) half of the fix for any publish-based driver: GNU
    ``timeout -k`` inside the container, so the publisher is TERM/KILLed
    at the bound no matter what happens host-side. ``run()`` below does
    not publish (it launches room_nav.py one-shot), but it applies the
    same wrapper to that process.
    """
    return _bounded(
        "ros2 topic pub --once %s std_msgs/msg/String '{data: \"%s\"}'"
        % (REQUEST_TOPIC, token), secs)


def _docker():
    return shutil.which('docker') or 'docker'


def _container_of(container):
    return container or os.environ.get('CONTAINER') or DEFAULT_CONTAINER


def docker_exec(container, command, timeout=None, capture=True):
    """``docker exec <container> bash -lc <command>``.

    Returns the CompletedProcess, or None when docker itself cannot run.
    A host-side timeout raises ``ExecutorTimeoutError`` instead of being
    swallowed as None: killing the local ``docker exec`` client does not
    kill the process inside the container (verified live - the
    in-container publisher survived as an orphan), so callers must not
    mistake "host gave up" for "command finished". Long-running commands
    carry their orphan guarantee from the in-container ``timeout``
    wrapper; this timeout is only the host backstop.
    """
    argv = [_docker(), 'exec', container, 'bash', '-lc', command]
    try:
        return subprocess.run(argv, capture_output=capture, text=True,
                              timeout=timeout)
    except subprocess.TimeoutExpired as exc:
        raise ExecutorTimeoutError(
            'docker exec in %r timed out after %ss (host backstop; the '
            'in-container process is bounded by its own `timeout`): %s'
            % (container, timeout, command)) from exc
    except OSError:
        return None


def _subscriber_count_from(topic_info_text):
    """Subscription count parsed from ``ros2 topic info -v``, or None."""
    import re
    match = re.search(r'Subscription count:\s*(\d+)',
                      topic_info_text or '')
    return int(match.group(1)) if match else None


def subscriber_count(container=None, topic=REQUEST_TOPIC,
                     timeout=DEFAULT_PREFLIGHT_TIMEOUT):
    """(b) preflight: subscribers on *topic* in the container.

    Returns the count, ``0`` when the topic is unknown (nothing is
    listening - ``ros2 topic info`` then exits 1 with "Unknown topic"),
    or None when the graph cannot be read within *timeout* (docker
    missing, container down, ROS graph slow). Never guesses: None means
    "unknown", 0 means "definitely nobody".
    """
    container = _container_of(container)
    cmd = _bounded('ros2 topic info %s -v' % topic, timeout)
    try:
        proc = docker_exec(container, '%s && %s' % (_ROS_SETUP, cmd),
                           timeout=timeout + KILL_GRACE + _HOST_SLACK)
    except ExecutorTimeoutError:
        return None
    if proc is None:
        return None
    text = (proc.stdout or '') + (proc.stderr or '')
    if proc.returncode == 0:
        return _subscriber_count_from(proc.stdout or '')
    if 'Unknown topic' in text:
        return 0
    return None


def require_subscriber(container=None, topic=REQUEST_TOPIC,
                       timeout=DEFAULT_PREFLIGHT_TIMEOUT):
    """Fail fast with ``NoSubscriberError`` if nothing listens on *topic*.

    Only a definite 0 raises ``NoSubscriberError``. An unreadable graph
    (None) raises ``ExecutorTimeoutError`` naming both possibilities -
    no subscriber, or a slow/unresponsive ROS graph - because they
    cannot be told apart from here. Returns the count when >= 1. Note
    the race this cannot close: a listener can die between this check
    and a publish, which is what the in-container ``timeout`` is for.
    """
    count = subscriber_count(container, topic=topic, timeout=timeout)
    if count is None:
        raise ExecutorTimeoutError(
            'could not determine subscribers on %s within %ss: either '
            'nothing is listening (no subscriber) or the ROS graph / '
            'docker exec is slow or unresponsive' % (topic, timeout))
    if count == 0:
        raise NoSubscriberError(
            'nothing is listening on %s (0 subscribers): a '
            '`ros2 topic pub --once` there would block until its timeout; '
            'start the listener (room_nav) first' % topic)
    return count


def sim_running(container=None):
    """True when the sim is up in the container and publishing the camera.

    The camera topic is the check that matters: Gazebo can be half-started
    (launch process alive, sensors not yet publishing), and publishing is
    what a scan actually needs.
    """
    container = _container_of(container)
    try:
        proc = docker_exec(container,
                           _ROS_SETUP + ' && timeout -k 2 15 ros2 topic list',
                           timeout=15 + KILL_GRACE + _HOST_SLACK)
    except ExecutorTimeoutError:
        return False
    if proc is None or proc.returncode != 0:
        return False
    return '/depth_cam/depth_cam' in (proc.stdout or '')


def _room_of(resolved):
    args = (resolved or {}).get('args') or {}
    return args.get('room')


def _token_of(resolved):
    """The room_nav request token for a resolved action, or None.

    ``resolve`` already computed ``command`` via ``actions.to_command``;
    recomputing here would duplicate that seam, so trust the dict and only
    fall back to the args if a caller built its own.
    """
    if not resolved:
        return None
    token = resolved.get('command')
    if token:
        return token
    import actions
    return actions.to_command(resolved.get('intent'),
                              resolved.get('args') or {})


def _load_state(container, name, timeout=30):
    """The state JSON room_nav wrote for ``name`` this run, parsed, or None."""
    dest = os.path.join(SCRATCH_DIR, name)
    try:
        proc = docker_exec(container, 'cat ' + dest, timeout=timeout,
                           capture=True)
    except ExecutorTimeoutError:
        return None
    if proc is None or proc.returncode != 0 or not (proc.stdout or '').strip():
        return None
    try:
        return json.loads(proc.stdout)
    except ValueError:
        return None


def _stop_of(resolved):
    """Operator-facing stop for *resolved*, or None when unknowable here.

    ``args.room`` is authoritative (``resolve`` filled it from the slot
    question over ``actions.ROOM_SLOTS`` == ``waypoints.STOPS`` keys). A
    caller that built its own dict may carry only the room_nav token, so
    fall back to inverting ``actions.to_command`` over the STOPS keys -
    still reusing waypoints/actions as owners, never a copied table.
    Bare ``s`` and unknown tokens yield None: no stop, hence no exact
    expectation (see ``expected_state_names``).
    """
    room = _room_of(resolved)
    try:
        import waypoints
        stops = waypoints.STOPS
    except Exception:
        return room
    if room in stops:
        return room
    token = _token_of(resolved)
    if token:
        import actions
        for stop in stops:
            if actions.to_command('inspect', dict(room=stop)) == token:
                return stop
    return None


def expected_state_names(resolved):
    """State filenames one ``run()`` of *resolved* must produce, in order.

    Deterministic, derived - never a quiet-period guess: the stop's
    waypoint keys come from ``waypoints.STOPS`` (its owner) and each key
    ``k`` implies ``state_<k>.json``, the exact stem ``room_nav.scan`` /
    ``publish_state`` writes (``label`` is the waypoint key in
    ``do_stop``). ``run()``'s one-shot process has exited by the time this
    is consulted, so the set is either fully present or honestly partial.

    Returns ``[]`` when no exact expectation exists: bare ``s``
    (scan-here) - its label is ``here`` and its waypoint depends on where
    the robot stands (``room_nav._nearest_waypoint``), so no filename can
    be derived host-side a priori. There the fallback is the set of files
    room_nav itself announced on stdout (``state ->`` lines), which is
    complete and deterministic for that single-scan command precisely
    because the one-shot process has exited - not a timing guess.
    """
    stop = _stop_of(resolved)
    if stop is None:
        return []
    import waypoints
    return ['state_%s.json' % key for key in waypoints.routes(stop)]


def _announced_names(stdout):
    """Basenames from room_nav's own ``state -> <path>`` lines, in order."""
    names = []
    for line in (stdout or '').splitlines():
        line = line.strip()
        if line.startswith('state ->'):
            path = line.split('->', 1)[1].strip()
            name = os.path.basename(path)
            if name not in names:
                names.append(name)
    return names


def _load_states(container, names):
    """Load every *names* file that is readable, preserving order.

    Each named file gets bounded retries (a written file can lag its
    stdout announcement by a beat). Missing/unreadable names are simply
    absent from the result - the caller compares against the expected
    set to tell complete from partial; nothing here assumes.
    """
    loaded = []
    for name in names:
        state = None
        for _ in range(_STATE_RETRIES):
            state = _load_state(container, name)
            if state is not None:
                break
            time.sleep(_STATE_RETRY_SECS)
        if state is not None:
            loaded.append(state)
    return loaded


def _assemble(loaded, expected_count):
    """Bare newest state (loop's contract) plus ``states`` when multi-scan.

    Single-scan results are returned exactly as loaded - no added keys,
    so tokens 1/2 behave byte-for-byte as before. Multi-scan results
    carry ``states`` (every loaded scan, in scan order) on a shallow
    copy of the newest scan: the file's own dict is never mutated, and
    ``states`` entries are the untouched per-file dicts. A result short
    of *expected_count* is stamped ``partial: True`` so it can never be
    mistaken for complete.
    """
    newest = loaded[-1]
    if len(loaded) == 1 and expected_count <= 1:
        return newest
    result = dict(newest)
    result['states'] = list(loaded)
    if len(loaded) < expected_count:
        result['partial'] = True
    return result


def _parse_grasp(stdout):
    """Grasp verdict dict from room_nav stdout, or None.

    room_nav prints ``grasp pickup: {'ok': True, ...}`` (a Python dict repr
    from ``grasp.py``). Parsed with ``ast.literal_eval`` - never ``eval``.
    The last such line wins. A malformed line yields ``None`` here, and
    ``run()`` then falls through to its normal scan handling, which fails
    honestly (no state) rather than inventing a verdict.
    """
    import ast
    found = None
    for line in (stdout or '').splitlines():
        line = line.strip()
        if line.startswith('grasp pickup:') or line.startswith('grasp drop:'):
            payload = line.split(':', 1)[1].strip()
            try:
                val = ast.literal_eval(payload)
            except Exception:
                continue
            if isinstance(val, dict) and 'ok' in val:
                found = val
    return found


def run(resolved, container=None, timeout=DEFAULT_TIMEOUT):
    """Execute one resolved action; return the fresh state dict or None.

    ``resolved`` is ``resolve.resolve()``'s output. Inspect/navigate drive
    to a room and scan it; pickup/drop (``g:<object>``/``d:<object>``) run
    the grasp executor via ``room_nav.dispatch`` -> ``grasp.py``. A ``None``
    command or a genuinely ``unsupported`` intent returns ``None`` without
    moving anything; a timed-out or failed scan also returns ``None``.
    The caller decides what None means (``loop`` reports it as an error and
    keeps no pretend-fresh state).

    Grasp tokens: the returned state (when a scan follows in the same
    room_nav run - it does not for ``g:``/``d:``) is stamped, and
    ``run.last_grasp`` always carries the parsed grasp dict
    (``{ok, method, held, reason, gripper, object_pose}``). A failed grasp
    (``ok=False``) returns ``None`` with ``run.last_error`` naming the
    failure - never a state, never a success claim. A verified grasp
    returns the prior-shape state dict with ``grasp`` stamped (the loop
    reads ``held``/``method`` from there; see ``loop.reply``).

    State files: room_nav writes one ``state_<waypoint-key>.json`` per
    view; the living room scans twice (couch then TV). The returned bare
    state is the *last* view's (loop's contract, unchanged), but a
    multi-scan stop also carries ``states`` - every scan in scan order -
    plus ``partial: True`` when fewer than the expected set (derived
    deterministically in ``expected_state_names``) were readable. A
    timed-out/failed scan that already wrote part of the expected set is
    returned the same way, labelled partial in ``run.last_error`` and in
    the result - never presented as complete.
    Orphan bound: ``room_nav.py`` runs under in-container
    ``timeout -k <grace> <timeout>`` (candidate a), so it cannot outlive
    *timeout* even if this host process dies; the host timeout is a
    slightly longer backstop (``ExecutorTimeoutError``). A preflight on
    /room_nav/request is deliberately NOT consulted here: this design
    launches its own ``room_nav.py``, so the topic is legitimately
    absent before the run (candidate b would false-fail every call) -
    ``require_subscriber`` is for publish-based drivers instead.
    ``run.last_error`` is set on every path: None on success, else a
    message naming the likely cause.
    """
    run.last_error = None
    run.last_grasp = None
    if not resolved or resolved.get('unsupported'):
        run.last_error = 'unsupported or empty resolved action; nothing executed'
        return None
    token = _token_of(resolved)
    if not token:
        run.last_error = 'no room_nav token for this action; nothing executed'
        return None
    container = _container_of(container)
    if not sim_running(container):
        run.last_error = ('sim not running (no /depth_cam/depth_cam in '
                          'the container; start it with ./sim/run.sh)')
        return None
    room = _room_of(resolved)
    expected = expected_state_names(resolved)

    try:
        docker_exec(container,
                    'rm -rf %s && mkdir -p %s && touch /tmp/loop_marker'
                    % (SCRATCH_DIR, SCRATCH_DIR))
    except ExecutorTimeoutError as exc:
        run.last_error = str(exc)
        return None
    # Quote the token: grasp tokens contain ':' but no shell specials;
    # quoting keeps a hand-built token with spaces from splitting.
    import shlex
    scan = _bounded('python3 room_nav.py %s' % shlex.quote(token), timeout)
    try:
        proc = docker_exec(
            container,
            '%s && cd %s && CAPTURE_DIR=%s exec %s'
            % (_ROS_SETUP, NAV_DIR, SCRATCH_DIR, scan),
            timeout=timeout + KILL_GRACE + _HOST_SLACK)
    except ExecutorTimeoutError as exc:
        run.last_error = (
            '%s; the scan was bounded in-container by `timeout -k %s %s`, '
            'so no room_nav.py publisher/scan survives'
            % (exc, _secs(KILL_GRACE), _secs(timeout)))
        return None
    if proc is None:
        run.last_error = 'docker unavailable; scan never started'
        return None
    # Grasp tokens carry their verdict on stdout (room_nav prints
    # "grasp pickup: {...}"). Parse it before any exit-code handling: a
    # failed grasp must surface as a failure even if the process exits 0,
    # and a verified grasp must not be lost to scan-state bookkeeping.
    grasp = _parse_grasp(proc.stdout)
    if grasp is not None:
        run.last_grasp = grasp
        if not grasp.get('ok'):
            run.last_error = ('grasp failed: %s'
                              % (grasp.get('reason') or 'no reason given'))
            return None
        base = _load_states(container, expected or _announced_names(proc.stdout))
        state = _assemble(base, len(expected or _announced_names(proc.stdout))) \
            if base else dict(grasp=dict(grasp))
        if isinstance(state, dict):
            state = dict(state)
            state['grasp'] = dict(grasp)
        return state
    if proc.returncode != 0:
        detail = ((proc.stderr or '') + (proc.stdout or '')).strip()
        if proc.returncode == 124:
            run.last_error = ('scan timed out after %ss: either nothing '
                              'was listening / ready (no subscriber, sim '
                              'not up) or the scan was slow or hung; the '
                              'in-container `timeout` reaped it, no orphan '
                              'survives' % _secs(timeout))
        else:
            run.last_error = ('room_nav.py failed (exit %d): %s'
                              % (proc.returncode, detail or '(no output)'))
        # Salvage scans already written before the failure - but only
        # when the expected set says this is partial, and labelled so.
        # Nothing announced/written keeps the plain None above.
        announced = _announced_names(proc.stdout)
        wanted = expected or announced
        loaded = _load_states(container, wanted) if wanted else []
        if loaded and len(loaded) < len(wanted):
            run.last_error += ('; partial result: %d of %d scans'
                               % (len(loaded), len(wanted)))
            return _assemble(loaded, len(wanted))
        return None

    names = _announced_names(proc.stdout)
    if expected:
        # Deterministic completion: exactly the expected set, in scan
        # order. Announced-but-unexpected files are ignored (stale
        # scratch cannot leak in; the scratch dir was wiped above).
        wanted = expected
    elif names:
        # No exact expectation (bare 's'): the one-shot process has
        # exited, so the announced set is final - see
        # expected_state_names. Single-scan by construction.
        wanted = names
    elif room:
        wanted = ['state_%s.json' % room]
    else:
        wanted = []
    loaded = _load_states(container, wanted)
    if not loaded:
        run.last_error = 'scan finished without a readable fresh state'
        return None
    if len(loaded) < len(wanted):
        run.last_error = ('partial result: %d of %d scans readable'
                          % (len(loaded), len(wanted)))
    return _assemble(loaded, len(wanted))


def _main(argv):
    import argparse
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('token', nargs='?', help='room_nav token (1/2/3) or room')
    ap.add_argument('--check', action='store_true',
                    help='report whether the sim is running, then exit')
    ap.add_argument('--check-subscriber', action='store_true',
                    help='report subscribers on /room_nav/request only '
                         '(publish-driver preflight; run() does not use it)')
    args = ap.parse_args(argv)
    if args.check_subscriber:
        try:
            count = require_subscriber()
        except NoSubscriberError as exc:
            print(str(exc))
            return 1
        except ExecutorTimeoutError as exc:
            print(str(exc))
            return 1
        print('listening: %d subscriber(s) on %s' % (count, REQUEST_TOPIC))
        return 0
    if args.check or not args.token:
        up = sim_running()
        print('sim running' if up else
              'sim not running (no /depth_cam/depth_cam in the container; '
              'start it with ./sim/run.sh)')
        return 0 if up else 1
    token = {'base': '1', 'kitchen': '2', 'living': '3'}.get(args.token,
                                                            args.token)
    resolved = dict(intent='inspect', args=dict(room=args.token), command=token,
                    unsupported=False)
    try:
        state = run(resolved)
    except ExecutorTimeoutError as exc:
        print('no fresh state: %s' % exc)
        return 1
    if state is None:
        print('no fresh state: %s' % (getattr(run, 'last_error', None)
                                      or 'sim not running or scan failed'))
        return 1
    if getattr(run, 'last_error', None):
        print(run.last_error)
    print(json.dumps(state, indent=2))
    return 0


if __name__ == '__main__':
    sys.exit(_main(sys.argv[1:]))
