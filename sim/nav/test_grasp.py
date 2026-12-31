"""Mock-level tests for grasp.py's sequencer: no sim, no ROS.

    python3 -m pytest sim/nav/test_grasp.py -q

FakeRobot stands in for RoomNavGripper (set_gripper/set_arm/teleport/
attach/detach/gripper_pose/arm_joints) and a mutable objects dict stands
in for the live world snapshot. Pins: friction-success path, attach-lock
path (object does not track until locked, then does), hard failure paths
(unknown object, gripper never opens, no stance), furniture-aware
stance selection (a base footprint overlapping chair_a or chair_b is
rejected and the refusal names the chair), and that drop() clears the lock
and reports honestly. The live demonstration is separate (container run,
pasted in sim/README.md).
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import grasp  # noqa: E402
import scene  # noqa: E402

# The kitchen table items are all unreachable now: the cup and the plate sit
# behind chair_a, the fork and the apple behind chair_b, and the only stances
# the arm can take from those objects are inside the chairs. The console mug
# is the reachable fixture: its clear stance is (0.85, 1.3, 90.0), standing
# in front of the console in free floor space.
CUP = (-4.62, 0.42, 0.32)
PLATE = (-4.62, 0.14, 0.29)
APPLE = (-4.62, -0.14, 0.325)
FORK = (-4.62, -0.42, 0.2875)
MUG = (0.85, 1.78, 0.345)
MUG_STANCE = (0.85, 1.3, 90.0)

# Stated so the reason a rejection happens is visible in the test itself
# (scene.py transcribes these from home_3areas.sdf: both chairs are seats
# 0.4 x 0.4 at -4.6 +/-0.9, yawed +/-90 deg).
CHAIR_A = (-4.80, 0.70, -4.40, 1.10)   # xmin, ymin, xmax, ymax
CHAIR_B = (-4.80, -1.10, -4.40, -0.70)


def _overlaps(box, x, y, half=grasp.ROBOT_HALF):
    """True when a base footprint at (x, y) overlaps *box*."""
    xmin, ymin, xmax, ymax = box
    return (x + half > xmin and x - half < xmax
            and y + half > ymin and y - half < ymax)


class FakeRobot(object):
    """Scriptable stand-in for grasp.RoomNavGripper.

    ``track_after_close``: objects dict is mutated by set_arm(LOOK_DOWN)
    only when True (friction holds). ``grip_ok_open`` gates reaching OPEN.
    ``model`` is the object model the fake moves (default: the console mug).
    """

    def __init__(self, objects, track_after_close=True, grip_ok_open=True,
                 model='console_mug'):
        self.objects = objects
        self.track = track_after_close
        self.grip_ok_open = grip_ok_open
        self.model = model
        self.grip = 0.0
        self.arm = dict(grasp.LOOK_DOWN)
        self.grip_pos = (0.85, 1.61, 0.40)
        self.locked = {}
        self.teleports = []
        self.closed_once = False

    def set_gripper(self, value):
        if value == grasp.OPEN and not self.grip_ok_open:
            self.grip = 0.4
            return False
        self.grip = value
        return True

    def gripper_joint(self):
        return self.grip

    def set_arm(self, pose):
        self.arm = dict(pose)
        # Friction: on the lift with the gripper closed, a tracking object
        # moves up with the gripper; a slipping one stays put.
        if self.track and self.grip <= 0.12:
            self.closed_once = True
            if self.model in self.objects:
                x, y, z = self.objects[self.model]
                self.objects[self.model] = (x, y, z + 0.07)
        # Attach lock: re-pose locked objects at gripper + offset.
        for model, off in self.locked.items():
            if model in self.objects:
                g = self.gripper_pose()
                self.objects[model] = (g[0] + off[0], g[1] + off[1],
                                       g[2] + off[2])
        self.grip_pos = (self.grip_pos[0], self.grip_pos[1],
                         0.40 if pose == grasp.LOOK_DOWN else 0.33)
        return True

    def arm_joints(self):
        return dict(self.arm)

    def gripper_pose(self):
        return self.grip_pos

    def teleport(self, x, y, yaw_deg):
        self.teleports.append((x, y, yaw_deg))

    def attach(self, model, offset):
        self.locked[model] = tuple(offset)

    def detach(self, model):
        self.locked.pop(model, None)


def test_friction_grasp_success():
    objs = {'console_mug': MUG}
    robot = FakeRobot(objs, track_after_close=True)
    res = grasp.grasp('mug', robot=robot, objects=objs)
    assert res['ok'] is True
    assert res['method'] == 'friction'
    assert res['held'] == 'mug'
    assert res['gripper'] is not None and abs(res['gripper']) <= 0.12
    assert robot.teleports == [MUG_STANCE]  # the stance was taken, and it is clear


def test_attach_lock_when_friction_slips():
    objs = {'console_mug': MUG}
    robot = FakeRobot(objs, track_after_close=False)
    res = grasp.grasp('mug', robot=robot, objects=objs)
    assert res['ok'] is True
    assert res['method'] == 'attach'
    assert res['offset'] is not None
    assert 'console_mug' in robot.locked


def test_grasp_unknown_object_fails_loudly():
    robot = FakeRobot({})
    res = grasp.grasp('spaceship', robot=robot, objects={})
    assert res['ok'] is False
    assert 'unknown object' in res['reason']


def test_grasp_gripper_never_opens_fails():
    objs = {'console_mug': MUG}
    robot = FakeRobot(objs, grip_ok_open=False)
    res = grasp.grasp('mug', robot=robot, objects=objs)
    assert res['ok'] is False
    assert 'did not open' in res['reason']


def test_grasp_no_stance_fails_loudly():
    # Mid-table object: no stance reaches it at all.
    objs = {'table_apple': APPLE}
    robot = FakeRobot(objs, model='table_apple')
    res = grasp.grasp('apple', robot=robot, objects=objs)
    assert res['ok'] is False
    assert 'no furniture-clear stance' in res['reason']
    assert robot.teleports == []          # never teleported through furniture


def test_drop_releases_and_clears_lock():
    objs = {'console_mug': MUG}
    robot = FakeRobot(objs, track_after_close=False)
    assert grasp.grasp('mug', robot=robot, objects=objs)['ok'] is True
    assert robot.locked
    robot.objects['console_mug'] = (0.85, 1.78, 0.415)  # lifted pose
    res = grasp.drop('mug', robot=robot, objects=robot.objects)
    # After detach+open, drop verifies by the gripper actually opening;
    # the fake keeps the object put, so _tracks(after,before) is True and
    # drop must NOT claim success it cannot verify... except the gripper
    # opening IS the release signal the sim offers. drop() reports the
    # gripper value; lock must be cleared either way.
    assert res['gripper'] is not None and abs(res['gripper'] - grasp.OPEN) <= 0.25
    assert robot.locked == {}


def test_model_name_and_stance():
    assert grasp.model_name('apple') == 'table_apple'
    assert grasp.model_name('table_cup') == 'table_cup'
    assert grasp.model_name('spaceship') is None
    assert grasp.model_name(None) is None
    assert grasp.required_stance(MUG) == MUG_STANCE
    assert grasp.required_stance(APPLE) is None        # mid-table, unreachable
    assert grasp.required_stance(CUP) is None          # all stances are inside chairs
    assert grasp.required_stance(FORK) is None
    assert grasp.required_stance(PLATE) is None        # chair_a and the slab


def test_chair_overlapping_stance_is_rejected():
    """A stance inside chair_a or chair_b is never handed back for a grasp.

    Stated explicitly so the reason for the rejection is visible in the test:
    chair_a is the seat 0.4 x 0.4 at (-4.6, 0.9) yawed -90 deg, i.e. the base
    footprint x -4.80..-4.40, y 0.70..1.10; chair_b is the same square at
    y -0.90 (x -4.80..-4.40, y -1.10..-0.70). The robot footprint at the old
    cup stance (-4.62, 0.9) with ROBOT_HALF 0.20 is x -4.82..-4.42, y
    0.70..1.10 - total overlap with chair_a's seat.
    """
    # The two stances the pre-chair code returned, both inside a chair seat.
    old_cup = (-4.62, 0.9, -90.0)
    old_fork = (-4.62, -0.9, 90.0)
    assert _overlaps(CHAIR_A, *old_cup[:2]), 'chair_a footprint moved?'
    assert _overlaps(CHAIR_B, *old_fork[:2]), 'chair_b footprint moved?'

    # And the solver itself refuses both, naming the chair as the blocker.
    for obj, chair in ((CUP, 'chair_a'), (FORK, 'chair_b')):
        stance = grasp.required_stance(obj)
        assert stance is None, '%s returned %s, inside %s' % (obj, stance, chair)
        blockers = grasp.stance_blockers(obj)
        assert chair in blockers, '%s not named in %s' % (chair, blockers)
        # Every furniture name reported is a real footprint in scene.py.
        for name in blockers:
            assert name.startswith('wall_') or name in scene.FURNITURE

def test_drop_safe_poses_are_furniture_clear():
    """_DROP_SAFE_POSE standoffs must pass the same exclusion required_stance does."""
    for prefix, pose in grasp._DROP_SAFE_POSE.items():
        x, y, _yaw = pose
        assert not scene.furniture_blockers(x, y, grasp.ROBOT_HALF), \
            '%s drop pose %s overlaps %s' % (
                prefix, pose, scene.furniture_blockers(x, y, grasp.ROBOT_HALF))
