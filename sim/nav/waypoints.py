"""Room waypoints for the 3-area home scene.

Each waypoint is a standoff pose where the robot camera takes in a whole
surface in a single frame. That is the point: one stop = one scan = one burst
of CV, so detection does not have to run continuously while the robot drives.

The poses were not hand-picked. ``sim/nav/geometry.py`` models the real camera
(pinhole, measured pitch/height/offset) and a search over the drivable area
picked the standoff that puts every target object inside the image with margin
to spare. ``python3 sim/nav/geometry.py --verify`` re-checks them and prints
the projected pixel coordinates.

Camera at the ``LOOK_DOWN`` arm pose: 0.450 m high, 0.256 m ahead of the robot
centre, pitched 18.5 deg down. Looking down that steeply, everything within
about 1.5 m is below the frame - the robot has to stand back and look in.
"""

import math

# Arm pose that puts the camera at ~0.45 m, pitched ~18.5 deg down.
LOOK_DOWN = dict(joint1=0.0, joint2=0.95, joint3=-0.55, joint4=1.50,
                 joint5=0.0)
# Level pose used while driving so the arm does not sweep near the floor.
ARM_TUCK = dict(joint1=0.0, joint2=0.833, joint3=0.0, joint4=0.833,
                joint5=0.0)

# Arm joints in the order the controller expects.
ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']

WAYPOINTS = {
    'kitchen': dict(x=-3.37, y=0.0, yaw=math.pi, room='kitchen',
                    aim=(-4.62, 0.0),
                    targets=[(-4.62, 0.42, 0.32), (-4.62, 0.14, 0.29),
                             (-4.62, -0.14, 0.325), (-4.62, -0.42, 0.2875)],
                    expect=['cup', 'plate', 'apple', 'fork']),
    'living_couch': dict(x=4.52, y=-0.12, yaw=-math.pi / 2, room='living',
                         aim=(4.5, -1.5),
                         targets=[(4.0, -1.45, 0.26), (4.35, -1.5, 0.26),
                                  (4.72, -1.45, 0.26), (5.0, -1.5, 0.24)],
                         expect=['remote', 'cushion', 'dog', 'blanket']),
    'living_tv': dict(x=4.5, y=0.55, yaw=math.pi / 2, room='living',
                      aim=(4.5, 1.58),
                      targets=[(4.5, 1.58, 0.42), (4.5, 1.58, 0.22),
                               (4.3, 1.58, 0.32), (4.7, 1.58, 0.32)],
                      expect=['tv', 'stand', 'tv', 'tv']),
    'base': dict(x=0.61, y=0.83, yaw=math.pi / 2, room='base',
                 aim=(0.6, 1.78),
                 targets=[(0.38, 1.78, 0.35), (0.85, 1.78, 0.345)],
                 expect=['toolbox', 'mug']),
}

# Driving waypoints, used only to get through doorways without clipping.
TRANSIT = {
    'kitchen': [(0.0, 0.0)],
    'living': [(0.0, 0.0), (2.7, 0.0)],
    'base': [(0.0, 0.0)],
}

# Operator-facing stop -> the waypoints to visit and scan, in order.
# The living room needs two: couch items face one way, the TV the other.
STOPS = {
    'base': ['base'],
    'kitchen': ['kitchen'],
    'living': ['living_couch', 'living_tv'],
}


def stop_names():
    return sorted(STOPS)


def routes(name):
    """Waypoint keys to visit for an operator-facing stop, in order."""
    return STOPS[name]
