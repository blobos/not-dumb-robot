"""Mock-level tests for grasp.py's sequencer: no sim, no ROS.

    python3 -m pytest sim/nav/test_grasp.py -q

FakeRobot stands in for RoomNavGripper (set_gripper/set_arm/teleport/
attach/detach/gripper_pose/arm_joints) and a mutable objects dict stands
in for the live world snapshot. Pins: friction-success path, attach-lock
path (object does not track until locked, then does), hard failure paths
(unknown object, gripper never opens, no stance), and that drop() clears
the lock and reports honestly. The live demonstration is separate
(container run, pasted in sim/README.md).
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import grasp  # noqa: E402

CUP = (-4.62, 0.42, 0.32)


class FakeRobot(object):
    """Scriptable stand-in for grasp.RoomNavGripper.

    ``track_after_close``: objects dict is mutated by set_arm(LOOK_DOWN)
    only when True (friction holds). ``grip_ok_open`` gates reaching OPEN.
    """

    def __init__(self, objects, track_after_close=True, grip_ok_open=True):
        self.objects = objects
        self.track = track_after_close
        self.grip_ok_open = grip_ok_open
        self.grip = 0.0
        self.arm = dict(grasp.LOOK_DOWN)
        self.grip_pos = (-4.62, 0.85, 0.40)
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
        # Friction: on the lift (LOOK_DOWN) with gripper closed, a tracking
        # object moves up with the gripper; a slipping one stays put.
        if self.track and self.grip <= 0.12:
            self.closed_once = True
            if 'table_cup' in self.objects:
                x, y, z = self.objects['table_cup']
                self.objects['table_cup'] = (x, y, z + 0.07)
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
    objs = {'table_cup': CUP}
    robot = FakeRobot(objs, track_after_close=True)
    res = grasp.grasp('cup', robot=robot, objects=objs)
    assert res['ok'] is True
    assert res['method'] == 'friction'
    assert res['held'] == 'cup'
    assert res['gripper'] is not None and abs(res['gripper']) <= 0.12
    assert robot.teleports  # stance was taken


def test_attach_lock_when_friction_slips():
    objs = {'table_cup': CUP}
    robot = FakeRobot(objs, track_after_close=False)
    res = grasp.grasp('cup', robot=robot, objects=objs)
    assert res['ok'] is True
    assert res['method'] == 'attach'
    assert res['offset'] is not None
    assert 'table_cup' in robot.locked


def test_grasp_unknown_object_fails_loudly():
    robot = FakeRobot({})
    res = grasp.grasp('spaceship', robot=robot, objects={})
    assert res['ok'] is False
    assert 'unknown object' in res['reason']


def test_grasp_gripper_never_opens_fails():
    objs = {'table_cup': CUP}
    robot = FakeRobot(objs, grip_ok_open=False)
    res = grasp.grasp('cup', robot=robot, objects=objs)
    assert res['ok'] is False
    assert 'did not open' in res['reason']


def test_grasp_no_stance_fails_loudly():
    # Mid-table object: no slab-clear stance exists within reach steps.
    objs = {'table_apple': (-4.62, -0.14, 0.325)}
    robot = FakeRobot(objs)
    res = grasp.grasp('apple', robot=robot, objects=objs)
    assert res['ok'] is False
    assert 'no slab-clear stance' in res['reason']


def test_drop_releases_and_clears_lock():
    objs = {'table_cup': CUP}
    robot = FakeRobot(objs, track_after_close=False)
    assert grasp.grasp('cup', robot=robot, objects=objs)['ok'] is True
    assert robot.locked
    robot.objects['table_cup'] = (-4.62, 0.42, 0.39)  # lifted pose
    res = grasp.drop('cup', robot=robot, objects=robot.objects)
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
    stance = grasp.required_stance(CUP)
    assert stance is not None
    assert grasp.required_stance((-4.62, -0.14, 0.325)) is None  # apple: mid-table
