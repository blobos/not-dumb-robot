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
``command`` token (inspect/navigate to a room, per ``actions.to_command``)
is executed; anything else - no token, or ``unsupported`` pickup/drop -
returns ``None`` having moved nothing, which the caller reports honestly
rather than papering over. ``None`` likewise means "no fresh state": the
sim is not running, the scan timed out, or room_nav wrote nothing. A
caller that gets ``None`` must not reuse a stale state as if it were new.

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
"""

import json
import os
import shutil
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

__all__ = ['run', 'sim_running']

DEFAULT_CONTAINER = 'jetrover_humble_dev'
NAV_DIR = '/root/ros2_ws/src/robot_gazebo/nav'
CAPTURES_DIR = NAV_DIR + '/../captures'
SCRATCH_DIR = '/tmp/loop_captures'
# One scan can drive a minute or more; room_nav's own timeouts sum to a few
# minutes for the living room's two views. Generous, but finite: a hung
# robot must come back as None, not hang the conversation.
DEFAULT_TIMEOUT = 300

_ROS_SETUP = ('source /opt/ros/humble/setup.bash && '
              'source /root/ros2_ws/install/setup.bash')


def _docker():
    return shutil.which('docker') or 'docker'


def _container_of(container):
    return container or os.environ.get('CONTAINER') or DEFAULT_CONTAINER


def docker_exec(container, command, timeout=None, capture=True):
    """``docker exec <container> bash -lc <command>``; never raises."""
    argv = [_docker(), 'exec', container, 'bash', '-lc', command]
    try:
        return subprocess.run(argv, capture_output=capture, text=True,
                              timeout=timeout)
    except (OSError, subprocess.SubprocessError):
        return None


def sim_running(container=None):
    """True when the sim is up in the container and publishing the camera.

    The camera topic is the check that matters: Gazebo can be half-started
    (launch process alive, sensors not yet publishing), and publishing is
    what a scan actually needs.
    """
    container = _container_of(container)
    proc = docker_exec(container,
                       _ROS_SETUP + ' && timeout 15 ros2 topic list')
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
    proc = docker_exec(container, 'cat ' + dest, timeout=timeout,
                       capture=True)
    if proc is None or proc.returncode != 0 or not (proc.stdout or '').strip():
        return None
    try:
        return json.loads(proc.stdout)
    except ValueError:
        return None



def run(resolved, container=None, timeout=DEFAULT_TIMEOUT):
    """Execute one resolved action; return the fresh state dict or None.

    ``resolved`` is ``resolve.resolve()``'s output. Only inspect/navigate
    with a room token actually drive the robot; a ``None`` command or an
    ``unsupported`` intent (pickup/drop - no executor in this stack)
    returns ``None`` without moving anything. A timed-out or failed scan
    also returns ``None``. The caller decides what None means (``loop``
    reports it as an error and keeps no pretend-fresh state).

    State file: room_nav writes one ``state_<stop>.json`` per view; the
    living room scans twice (couch then TV). The state that describes the
    room after a stop is the *last* view's, so prefer it - same file stem
    room_nav used in that run.
    """
    if not resolved or resolved.get('unsupported'):
        return None
    token = _token_of(resolved)
    if not token:
        return None
    container = _container_of(container)
    if not sim_running(container):
        return None
    room = _room_of(resolved)

    docker_exec(container,
                'rm -rf %s && mkdir -p %s && touch /tmp/loop_marker'
                % (SCRATCH_DIR, SCRATCH_DIR))
    proc = docker_exec(
        container,
        '%s && cd %s && CAPTURE_DIR=%s exec python3 room_nav.py %s'
        % (_ROS_SETUP, NAV_DIR, SCRATCH_DIR, token),
        timeout=timeout)
    if proc is None or proc.returncode != 0:
        return None

    names = []
    for line in (proc.stdout or '').splitlines():
        line = line.strip()
        if line.startswith('state ->'):
            path = line.split('->', 1)[1].strip()
            names.append(os.path.basename(path))
    if not names and room:
        names = ['state_%s.json' % room]
    for name in reversed(names):
        state = _load_state(container, name)
        if state is not None:
            return state
    return None


def _main(argv):
    import argparse
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('token', nargs='?', help='room_nav token (1/2/3) or room')
    ap.add_argument('--check', action='store_true',
                    help='report whether the sim is running, then exit')
    args = ap.parse_args(argv)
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
    state = run(resolved)
    if state is None:
        print('no fresh state (sim not running or scan failed)')
        return 1
    print(json.dumps(state, indent=2))
    return 0


if __name__ == '__main__':
    sys.exit(_main(sys.argv[1:]))
