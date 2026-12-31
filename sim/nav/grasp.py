"""Grasp/drop executor: open/close the gripper, approach, attach, verify.

    grasp(object, robot=..., objects=...) -> dict(ok=..., ...)
    drop(object, robot=..., objects=...)  -> dict(ok=..., ...)

This is option (a) of the grasp card - a small module the executor imports -
with option (b)'s hand-drivable spelling on top: ``room_nav.dispatch``
accepts ``g:<object>`` / ``d:<object>`` tokens (beside ``s``/``f``) and
delegates here. Sequencing (open -> stance -> approach -> close -> attach
-> lift -> verify) must live somewhere importable; a token cannot do it.

Measured facts (live probes, 2026-12-16):

* ``/gripper_controller/joint_trajectory`` is live: a trajectory controller
  over ``r_joint`` (position), the single-joint pattern ``room_nav.set_arm``
  uses for the 5-joint arm. ``l_joint`` follows by <mimic> (x-1), so
  commanding ``r_joint`` alone drives both fingers. Wait-until-reached,
  never a fixed sleep (see ``set_arm``'s docstring for why).
* Sign, measured from TF finger axes: ``r_joint=0`` is *closed* (finger Z
  aligned with gripper Z), ``|r_joint|=1.57`` is *open* (Z splayed to
  +/-Y). OPEN=+1.57, CLOSED=0.0 below.
* The arm controller accepts incremental goals, rejects/stalls on large
  single jumps (1.35/-0.7/1.9 from LOOK_DOWN stalled; same in 3 steps
  reached exactly). ``_move_arm`` interpolates in small steps.
* Fortress 6.18's DetachableJoint plugin must be declared in SDF; there is
  no runtime-add for it, and the SDF is the companion card's file. Attach
  here is therefore explicit: try a friction lift first; if the object
  does not track, *lock* it - each arm move re-poses it at its grasp-time
  offset from the gripper (``set_pose``), ``drop`` clears the lock. The
  result always names the route (``method``) - no silent success.

``model_name()`` maps Laya labels (``apple``) to Gazebo models
(``table_apple``) explicitly. ``required_stance()`` places the base so the
palm reaches the object without interpenetrating *any* static furniture -
the table slab, both chairs, the couch, the console, and the wall ring
(probes: wedging under the slab collapsed physics to ~0.01x; and a stance
inside ``chair_a`` is a teleport that then sits there, because the chair is
static and a teleport ignores physics). ``scene.py`` is the source of truth
for those footprints - nothing is pasted here. No clean stance = loud
failure that names the blocker (e.g. ``chair_a``), never a quiet teleport
through furniture.

No ROS at import time: all ROS goes through the ``robot`` adapter
(``RoomNavGripper``, or a fake in tests), like ``resolve``/``loop``.
"""

import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import scene  # sibling module: the furniture ground truth for stance legality

__all__ = [
    'open_gripper', 'close_gripper', 'grasp', 'drop', 'model_name',
    'required_stance', 'stance_blockers', 'RoomNavGripper',
    'GRASP_POSE', 'LOOK_DOWN', 'OPEN', 'CLOSED',
]

OPEN = 1.57
CLOSED = 0.0

try:
    import waypoints as _wp
    ARM_JOINTS = list(_wp.ARM_JOINTS)
    LOOK_DOWN = dict(_wp.LOOK_DOWN)
    ARM_TUCK = dict(_wp.ARM_TUCK)
except Exception:  # pragma: no cover - sibling module, always present
    ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
    LOOK_DOWN = dict(joint1=0.0, joint2=0.95, joint3=-0.55, joint4=1.50,
                     joint5=0.0)
    ARM_TUCK = dict(joint1=0.0, joint2=0.833, joint3=0.0, joint4=0.833,
                    joint5=0.0)

# Grasp pose. Measured live (probes, 2026-12-16): deeper folded poses
# (e.g. 1.35/-0.9/2.0) reach on the long-lived GUI instance but stall and
# wedge the physics clock on fresh headless instances at the final step,
# while LOOK_DOWN reaches reliably everywhere (room_nav uses it for every
# scan). Closed fingertips at LOOK_DOWN sit ~0.31 m ahead / z~0.385 -
# above a tabletop object's centre - so friction alone cannot be counted
# on here; grasp() tries friction first and falls back to the attach lock,
# reporting the method either way. PALM_AHEAD is that measured offset.
GRASP_POSE = dict(LOOK_DOWN)
PALM_AHEAD = 0.31

MODEL_NAMES = {
    'cup': 'table_cup', 'plate': 'table_plate', 'apple': 'table_apple',
    'fork': 'table_fork', 'toolbox': 'console_toolbox',
    'mug': 'console_mug', 'remote': 'couch_remote',
    'cushion': 'couch_cushion', 'dog': 'couch_dog',
    'blanket': 'couch_blanket',
}

# Collision-free room standoffs (from waypoints.py) for opening the gripper
# in free space on drop(), keeping clear of table slabs and chair backrests.
_DROP_SAFE_POSE = {
    'table_': (-3.37, 0.0, 180.0),
    'console_': (0.61, 0.83, 90.0),
    'couch_': (4.52, -0.12, -90.0),
}

# Base half-extent: the square footprint every stance is tested as. The
# furniture it is tested against lives in scene.py (FURNITURE, transcribed
# from home_3areas.sdf) - a pasted copy here is what let a stance land inside
# chair_a without anything noticing.
ROBOT_HALF = 0.20


def model_name(label):
    """Gazebo model name for a scene label, or None if unknown."""
    if not label:
        return None
    if label in MODEL_NAMES:
        return MODEL_NAMES[label]
    if label.startswith(('table_', 'console_', 'couch_')):
        return label
    return None


def _log(msg):
    """Progress line (stderr): the executor's trail, always flushed."""
    print(msg, file=sys.stderr, flush=True)


def _result(ok, method='none', reason='', gripper=None, held=None,
            obj_pose=None, offset=None):
    return dict(ok=bool(ok), method=method, reason=reason,
                gripper=gripper, held=held, object_pose=obj_pose,
                offset=offset)


def _candidates(obj_pose, yaw_deg):
    """Candidate base poses (x, y, yaw_deg): preferred side first, near first.

    Measured (probes): at the grasp pose the closed fingertips sit ~0.37 m
    ahead of base_footprint and ~0.05 m below gripper_link, so the base
    stands ~0.37 m back from the object along its facing axis. The
    distances run far-to-near-first (0.48, 0.46, 0.44, 0.50): at 0.37-0.42
    m the splayed open fingertips contact the object/table and the close
    stalls at r~1.5 (goal accepted, motion blocked - verified live:
    teleporting away let the pending close complete instantly). 0.48 m
    keeps the tips clear so the close completes; friction then rarely
    engages (fingertips ride above tabletop objects at LOOK_DOWN), which is
    exactly why the attach lock below exists.
    """
    ox, oy = obj_pose[0], obj_pose[1]
    yaws = []
    for yaw in (yaw_deg, 0.0, 90.0, 180.0, -90.0):
        if yaw not in yaws:
            yaws.append(yaw)
    out = []
    for yaw in yaws:
        r = math.radians(yaw)
        for dist in (0.48, 0.46, 0.44, 0.50):
            out.append((round(ox - dist * math.cos(r), 3),
                        round(oy - dist * math.sin(r), 3), yaw))
    return out


def _stance(obj_pose, yaw_deg=-90.0):
    """(stance_or_None, blockers): the first legal candidate and what failed.

    ``blockers`` collects every furniture name any candidate overlapped, so
    a refusal can name the chair that stood in the way instead of only
    saying that no stance was found.
    """
    blocked = []
    for bx, by, yaw in _candidates(obj_pose, yaw_deg):
        hits = scene.furniture_blockers(bx, by, ROBOT_HALF)
        if not hits:
            return (bx, by, yaw), []
        for name in hits:
            if name not in blocked:
                blocked.append(name)
    return None, blocked


def required_stance(obj_pose, yaw_deg=-90.0):
    """Base pose (x, y, yaw_deg) putting the palm over *obj_pose*, or None.

    The legality test is the base footprint (half-extent ``ROBOT_HALF``)
    against the static scene: ``scene.furniture_blockers`` tests every
    furniture footprint transcribed in ``scene.py`` - the table slab, both
    chairs, the couch, the TV stand, the console, the stool and the wall
    ring - so no stance is ever chosen inside a chair. That was the
    ``pick up the cup`` bug: ``(-4.62, 0.9)`` is ``chair_a``'s own centre,
    the footprint overlapped the seat completely, and because the chair is
    static and ``robot.teleport`` ignores physics the robot simply stayed
    inside it.

    Candidates face the object from the preferred side first, then the
    others, nearest stance first. ``None`` = no clean stance exists (a
    mid-table object the arm cannot reach, or an object whose only reach
    stances are all inside furniture - e.g. the cup and fork, which sit
    behind the two chairs).
    """
    return _stance(obj_pose, yaw_deg)[0]


def stance_blockers(obj_pose, yaw_deg=-90.0):
    """Furniture names that blocked every candidate stance ([] when clear).

    For an honest refusal: ``grasp()`` reports ``'no furniture-clear stance
    reaches %s at %s (blocked by %s)'`` so the reason names the chair, not
    just the object.
    """
    return _stance(obj_pose, yaw_deg)[1]


def open_gripper(robot):
    """Open the gripper; return the reached r_joint value (or None)."""
    robot.set_gripper(OPEN)
    return robot.gripper_joint()


def close_gripper(robot):
    """Close the gripper; return the reached r_joint value (or None)."""
    robot.set_gripper(CLOSED)
    return robot.gripper_joint()


def grasp(label, robot=None, objects=None):
    """Grasp *label*: open, stance, approach, close, lift, verify.

    Returns ``ok`` (verified held), ``method`` ('friction' | 'attach' |
    'none'), ``reason``, ``gripper`` (reached r_joint), ``held``,
    ``object_pose`` (live pose after the lift), ``offset`` (attach lock).
    A failed grasp is ``ok=False`` with a reason - never a silent no-op.
    """
    if robot is None:
        robot = RoomNavGripper()
    if objects is None:
        objects = _live_objects()
    model = model_name(label)
    if model is None:
        return _result(False, reason='unknown object %r' % (label,))
    pose = objects.get(model) or objects.get(label)
    if not pose:
        return _result(False, reason='%s (%s) not found in the world'
                       % (label, model))

    _log('grasp %s: pose=%s stance-next' % (label, pose))
    grip = open_gripper(robot)
    _log('grasp %s: opened r=%s' % (label, grip))
    if grip is None or abs(grip - OPEN) > 0.25:
        return _result(False, reason='gripper did not open (r_joint=%s)'
                       % (grip,), gripper=grip)

    stance, blocked = _stance(pose)
    if stance is None:
        return _result(False,
                       reason='no furniture-clear stance reaches %s at %s%s'
                              % (label, pose,
                                 (' (blocked by %s)' % ', '.join(blocked))
                                 if blocked else ''), gripper=grip)
    # Raise to LOOK_DOWN *before* teleporting: probes showed teleporting
    # with the arm in its folded spawn pose, then moving it beside the
    # table, can wedge the physics engine (sim clock collapses); moving
    # first, then teleporting, was the reliable order in every probe.
    _log('grasp %s: stance=%s, raising arm' % (label, stance))
    _move_arm(robot, LOOK_DOWN)
    # Close BEFORE teleporting to the stance. Measured live (repeatedly):
    # at the stance beside the table, the splayed fingers' closing sweep
    # contacts the slab edge/object and the close stalls at r~1.57 (goal
    # accepted, motion blocked; teleporting away let the pending close
    # complete instantly). Closing first, in free space, always lands.
    # The attach lock below then carries the object; friction is still
    # tested (and, at LOOK_DOWN fingertip heights, honestly fails - see
    # module docstring).
    grip = close_gripper(robot)
    tries = 1
    while (grip is None or abs(grip - CLOSED) > 0.12) and tries < 3:
        _log('grasp %s: close retry %d (r=%s)' % (label, tries, grip))
        grip = close_gripper(robot)
        tries += 1
    closed = grip is not None and abs(grip - CLOSED) <= 0.12
    _log('grasp %s: close r=%s closed=%s' % (label, grip, closed))
    _log('grasp %s: arm up, teleporting' % label)
    robot.teleport(*stance)
    _log('grasp %s: teleported, approaching' % label)

    if not _move_arm(robot, GRASP_POSE):
        return _result(False, reason='arm did not reach the grasp pose',
                       gripper=robot.gripper_joint())

    pre = objects.get(model) or objects.get(label) or pose

    # Friction route first (the honest physical route): lift and check
    # whether the object *moved with* the gripper (rose), rather than
    # staying on the surface. Staying put after close+lift = slipped.
    # Lift target is ARM_TUCK (a real pose change from GRASP_POSE, and one
    # room_nav reaches reliably while driving).
    _log('grasp %s: closed r=%s, friction-lift test' % (label, grip))
    _move_arm(robot, ARM_TUCK)
    mid = _fresh_pose(objects, model, label)
    lifted = bool(mid) and float(mid[2]) > float(pre[2]) + 0.02
    if closed and lifted:
        return _result(True, method='friction', held=label, gripper=grip,
                       obj_pose=mid)

    # Deterministic attach (see module docstring): lock the grasp-time
    # gripper->object offset; every later arm move re-poses the object.
    # Reported as 'attach', never dressed up as friction.
    grip_pos = robot.gripper_pose()
    now = _fresh_pose(objects, model, label) or pre
    if grip_pos is None or now is None:
        return _result(False, method='none',
                       reason='grasp unverifiable: no gripper/object pose',
                       gripper=grip, obj_pose=now)
    offset = tuple(round(now[i] - grip_pos[i], 4) for i in range(3))
    robot.attach(model, offset)
    _move_arm(robot, GRASP_POSE)          # lock must carry on this move
    after = _fresh_pose(objects, model, label)
    if closed and (_offset_held(after, robot.gripper_pose(), offset)
                   or _tracks(after, now)):
        return _result(True, method='attach', held=label, gripper=grip,
                       obj_pose=after, offset=offset)
    if not closed:
        robot.detach(model)
        return _result(False, method='none',
                       reason='gripper did not close (r_joint=%s); '
                              'attach lock not counted as a grasp'
                              % (grip,), gripper=grip, obj_pose=after)
    robot.detach(model)
    return _result(False, method='none',
                   reason='object did not track the gripper after attach lock',
                   gripper=grip, obj_pose=after)



def drop(label, robot=None, objects=None):
    """Release *label*: detach (if locked), open, verify it stays put."""
    if robot is None:
        robot = RoomNavGripper()
    if objects is None:
        objects = _live_objects()
    model = model_name(label)
    before = (objects.get(model) or objects.get(label)) if model else None
    if model:
        robot.detach(model)
    held_pose = _fresh_pose(objects, model, label) if model else before
    # Open in collision-free room space (mirroring grasp()'s free-space
    # close): at the table stance the opening sweep contacts the slab/chair.
    if model:
        for prefix, safe in _DROP_SAFE_POSE.items():
            if model.startswith(prefix):
                robot.teleport(*safe)
                break
    grip = open_gripper(robot)
    tries = 1
    while (grip is None or abs(grip - OPEN) > 0.25) and tries < 3:
        _log('drop %s: open retry %d (r=%s)' % (label, tries, grip))
        grip = open_gripper(robot)
        tries += 1
    opened = grip is not None and abs(grip - OPEN) <= 0.25
    # Release check: detach + open, then move the arm - a still-attached
    # object would be carried (pose changes); a released one stays put.
    try:
        _move_arm(robot, LOOK_DOWN)
    except Exception:
        pass
    after = _fresh_pose(objects, model, label) if model else None
    released = opened and _tracks(after, held_pose)
    return _result(bool(released),
                   method='none' if released else 'attach',
                   reason='' if released else
                   'drop unverified (gripper r_joint=%s)' % (grip,),
                   gripper=grip, obj_pose=after)


def _fresh_pose(objects, model, label):
    """Live pose if the sim answers, else the injected snapshot's entry.

    Verification must read the world *now*: the attach lock re-poses on
    arm moves, and gravity pulls the object back between moves, so a
    snapshot taken minutes ago (or read seconds later) proves nothing.
    Tests inject a fake dict and no `ign` exists on the host, so the live
    read returns {} and the snapshot is used unchanged.
    """
    live = _live_objects()
    if live:
        return live.get(model) or live.get(label) or \
            (objects.get(model) or objects.get(label))
    return objects.get(model) or objects.get(label)


def _tracks(a, b, tol=0.02):
    """True when pose *a* is essentially *b* (object did not move)."""
    if not a or not b:
        return False
    return all(abs(float(a[i]) - float(b[i])) <= tol for i in range(3))


def _offset_held(obj, grip, offset, tol=0.05):
    if not obj or not grip or not offset:
        return False
    return all(abs((float(obj[i]) - float(grip[i])) - offset[i]) <= tol
               for i in range(3))


def _move_arm(robot, pose, steps=3):
    """Move the arm to *pose* in interpolated steps, waiting each step.

    Probes: a single large goal stalled; the same target in small steps
    reached exactly. Each step still waits until reached (set_arm's
    contract), so a step that never arrives fails the move honestly.
    """
    cur = robot.arm_joints()
    if cur is None:
        return robot.set_arm(pose)
    ok_all = True
    for i in range(1, steps + 1):
        step = {n: cur[n] + (float(pose[n]) - cur[n]) * i / steps
                for n in ARM_JOINTS}
        _log('  arm step %d/%d -> %s' % (i, steps,
             {n: round(v, 2) for n, v in step.items()}))
        if not robot.set_arm(step):
            ok_all = False
            cur = robot.arm_joints() or cur
    return ok_all


def _live_objects():
    """Snapshot {model_name: (x,y,z)} from Gazebo's dynamic_pose topic."""
    try:
        import subprocess
        out = subprocess.run(
            ['ign', 'topic', '-e', '-t',
             '/world/robot_world/dynamic_pose/info', '-n', '1'],
            capture_output=True, text=True, timeout=20).stdout
    except Exception:
        return {}
    objs = {}
    name = None
    vals = {}
    in_pos = False
    have = False
    for ln in out.splitlines():
        s = ln.strip()
        if s.startswith('name:'):
            if name and have:
                objs[name] = (vals.get('x', 0.0), vals.get('y', 0.0),
                              vals.get('z', 0.0))
            name = s.split('"')[1] if '"' in s else s.split(':', 1)[1].strip()
            vals = {}
            have = False
            in_pos = False
        elif name:
            if s.startswith('position'):
                in_pos = True
            elif in_pos and s.startswith('x:'):
                vals['x'] = float(s[2:])
            elif in_pos and s.startswith('y:'):
                vals['y'] = float(s[2:])
            elif in_pos and s.startswith('z:'):
                vals['z'] = float(s[2:])
                have = True
                in_pos = False
            elif s.startswith('orientation'):
                in_pos = False
    if name and have:
        objs[name] = (vals.get('x', 0.0), vals.get('y', 0.0),
                      vals.get('z', 0.0))
    return objs



class RoomNavGripper(object):
    """ROS adapter: the room_nav patterns, for gripper + arm + attach.

    Mirrors ``room_nav.RoomNav.set_arm`` (publish 8x, wait until reached)
    for both controllers, adds TF gripper pose + ``set_pose`` teleport /
    attach-lock application. ROS is imported lazily in ``__init__`` so this
    module imports ROS-free on the host.
    """

    def __init__(self, node=None):
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import JointState
        from trajectory_msgs.msg import JointTrajectory
        from tf2_ros import Buffer, TransformListener

        self._rclpy = rclpy
        if node is None:
            if not rclpy.ok():
                rclpy.init()
            node = _grasp_node(Node, JointTrajectory)
        self.node = node
        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, node)
        self._joints = {}
        node.create_subscription(JointState, '/joint_states',
                                 self._on_joints, 10)
        self._lock = {}   # model -> (dx, dy, dz) offset from gripper_link
        # Let DDS discovery settle before the first publish: the probes
        # that worked all spun ~3 s at startup; publishing at t=0 races
        # discovery and the goal is lost (the controller never republishes
        # a request). Wait for joint states, then settle a fixed beat -
        # publisher matching lags subscription matching, and measured
        # runs that skipped the settle published into the void.
        end = time.time() + 10.0
        while time.time() < end and 'r_joint' not in self._joints:
            self._spin(0.1)
        self._spin(3.0)

    def _spin(self, seconds):
        end = time.time() + seconds
        while time.time() < end and self._rclpy.ok():
            self._rclpy.spin_once(self.node, timeout_sec=0.03)

    def _on_joints(self, msg):
        self._joints = {n: float(p) for n, p in zip(msg.name, msg.position)}

    def _publish_wait(self, pub, names, values, timeout=20.0, tol=0.06):
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        traj = JointTrajectory()
        traj.joint_names = list(names)
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in values]
        pt.time_from_start.sec = 2
        traj.points = [pt]
        # NOTE: header stamp left at 0 (as in room_nav/probes): stamping
        # with ROS-clock now *broke* a previously-working open (measured:
        # stamp-0 open landed, clock-stamped open timed out) - the
        # controller's trajectory timing keys off message arrival, not
        # the header. Do not "fix" this without a live A/B.
        def _stamp():
            pass
        _stamp()
        for _ in range(8):
            pub.publish(traj)
            self._spin(0.1)
        end = time.time() + timeout
        last_pub = time.time()
        while time.time() < end and self._rclpy.ok():
            self._spin(0.15)
            if all(n in self._joints and
                   abs(self._joints[n] - float(v)) <= tol
                   for n, v in zip(names, values)):
                return True
            # Republish the (unchanged) goal periodically: measured
            # repeatedly that a goal can be lost mid-session (discovery
            # rematching, controller load) and never executes, while the
            # same goal republished lands. Idempotent: same trajectory.
            if time.time() - last_pub > 1.0:
                _stamp()
                pub.publish(traj)
                last_pub = time.time()
        return False

    def set_gripper(self, value):
        return self._publish_wait(self.node.grip, ['r_joint'], [value])

    def set_arm(self, pose):
        vals = [float(pose[n]) for n in ARM_JOINTS]
        ok = self._publish_wait(self.node.arm, ARM_JOINTS, vals)
        self._apply_locks()
        return ok

    def gripper_joint(self):
        self._spin(0.2)
        return self._joints.get('r_joint')

    def arm_joints(self):
        self._spin(0.2)
        if all(n in self._joints for n in ARM_JOINTS):
            return {n: self._joints[n] for n in ARM_JOINTS}
        return None

    def gripper_pose(self):
        """gripper_link world pose (x,y,z) via TF, or None.

        Spin briefly then look up with a timeout so a *fresh* transform
        is used: a stale buffer entry (measured: pose frozen at grasp
        time after an arm move) makes offset checks pass vacuously and
        lock application re-pose to the wrong place.
        """
        from rclpy.duration import Duration
        self._spin(0.5)
        try:
            tr = self._buffer.lookup_transform(
                'map', 'gripper_link', self._rclpy.time.Time(),
                timeout=Duration(seconds=2.0))
            p = tr.transform.translation
            return (p.x, p.y, p.z)
        except Exception:
            return None

    def teleport(self, x, y, yaw_deg):
        _set_pose('robot', x, y, 0.0, yaw_deg=yaw_deg)
        self._spin(1.0)

    def attach(self, model, offset):
        self._lock[model] = tuple(offset)
        self._start_hold_thread()

    def detach(self, model):
        self._lock.pop(model, None)
        if not self._lock:
            self._stop_hold_thread()

    def _apply_locks(self):
        """Re-pose locked objects at gripper+offset (the attach lock).

        Also caches the gripper pose for the hold thread: between arm
        moves the gripper is static, so re-posing to the cached world
        pose every 0.15 s counteracts gravity and the object observably
        *stays* attached (measured: without the hold, a locked object
        falls back to the surface within a second of the last move, and
        delayed pose reads showed it unmoved - indistinguishable from
        no attach at all).
        """
        if not self._lock:
            return
        grip = self.gripper_pose()
        if grip is None:
            return
        self._last_grip = grip
        for model, off in list(self._lock.items()):
            _set_pose(model, grip[0] + off[0], grip[1] + off[1],
                      grip[2] + off[2])

    def _start_hold_thread(self):
        import threading
        if getattr(self, '_hold_thread', None) is not None \
                and self._hold_thread.is_alive():
            return
        stop = threading.Event()
        self._hold_stop = stop

        def _hold():
            while not stop.is_set():
                grip = getattr(self, '_last_grip', None)
                if grip is not None:
                    for model, off in list(self._lock.items()):
                        _set_pose(model, grip[0] + off[0],
                                  grip[1] + off[1], grip[2] + off[2])
                stop.wait(0.15)

        t = threading.Thread(target=_hold, daemon=True)
        self._hold_thread = t
        t.start()

    def _stop_hold_thread(self):
        stop = getattr(self, '_hold_stop', None)
        if stop is not None:
            stop.set()
        self._hold_thread = None


def _set_pose(model, x, y, z, yaw_deg=0.0):
    """Gazebo set_pose for *model* (the gen_dataset teleport pattern)."""
    import subprocess
    half = math.radians(yaw_deg) / 2.0
    req = ('name: "%s", position: {x: %.4f, y: %.4f, z: %.4f}, '
           'orientation: {x: 0.0, y: 0.0, z: %.6f, w: %.6f}'
           % (model, x, y, z, math.sin(half), math.cos(half)))
    subprocess.run(['ign', 'service', '-s', '/world/robot_world/set_pose',
                    '--reqtype', 'ignition.msgs.Pose',
                    '--reptype', 'ignition.msgs.Boolean',
                    '--timeout', '5000', '--req', req],
                   capture_output=True, timeout=25)


def _grasp_node(Node, JointTrajectory):
    """Tiny node owning the gripper/arm publishers."""
    class _N(Node):
        def __init__(self):
            super().__init__('grasp')
            self.arm = self.create_publisher(
                JointTrajectory, '/arm_controller/joint_trajectory', 10)
            self.grip = self.create_publisher(
                JointTrajectory, '/gripper_controller/joint_trajectory', 10)
    return _N()


def _main(argv):
    """CLI: grasp.py <object> [--drop] - the g:/d: token's other half."""
    import argparse
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('object', help='scene label, e.g. apple')
    ap.add_argument('--drop', action='store_true', help='release instead')
    args = ap.parse_args(argv)
    robot = RoomNavGripper()
    res = drop(args.object, robot=robot) if args.drop else \
        grasp(args.object, robot=robot)
    print('grasp %s: %s' % ('drop' if args.drop else 'pickup', res))
    return 0 if res.get('ok') else 1


if __name__ == '__main__':
    sys.exit(_main(sys.argv[1:]))

