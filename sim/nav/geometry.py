"""Camera visibility geometry for the JetRover scene camera.

Everything here is plain maths so it can be unit-tested and used offline while
choosing waypoints. The numbers come from the live simulation:

* camera mounted on the arm, ``depth_cam_link``
* at arm pose ``LOOK_DOWN`` it sits 0.256 m ahead of the robot centre (odom
  origin) and 0.450 m above the floor, pitched 18.5 deg down
* ``horizontal_fov`` 1.047 rad, image 640x400

The camera is a plain pinhole, so ``fy`` equals ``fx`` (square pixels) and the
vertical field of view follows from the aspect ratio.
"""

import math

IMAGE_W = 640
IMAGE_H = 400
HFOV = 1.047

# Arm pose LOOK_DOWN as measured from /tf.
CAM_HEIGHT = 0.450
CAM_FORWARD = 0.256
CAM_PITCH_DOWN = math.radians(18.5)

FX = IMAGE_W / (2.0 * math.tan(HFOV / 2.0))
FY = FX
VCOV = IMAGE_H / (2.0 * FY)  # tan(vfov / 2), square pixels
HCOV = math.tan(HFOV / 2.0)  # tan(hfov / 2)


def _basis(yaw, pitch_down):
    """Camera basis vectors: forward, right, up (world frame, z up).

    Right-handed triple ``right x forward == up``. For yaw 0 the camera looks
    along +X, so +Y is on its left and appears on the left of the image.
    """
    cp, sp = math.cos(pitch_down), math.sin(pitch_down)
    cy, sy = math.cos(yaw), math.sin(yaw)
    forward = (cp * cy, cp * sy, -sp)
    right = (sy, -cy, 0.0)
    # up = right x forward, which works out to (sp*cy, sp*sy, cp): mostly +Z,
    # tilted towards the way the camera faces.
    up = (sp * cy, sp * sy, cp)
    return forward, right, up


def project(point, cam_xy, yaw, pitch_down=CAM_PITCH_DOWN,
            height=CAM_HEIGHT):
    """Project a world point into pixel coordinates.

    Returns ``(u, v, depth)`` where u grows right and v grows down, or
    ``None`` when the point is behind the camera.
    """
    f, r, u_ax = _basis(yaw, pitch_down)
    d = (point[0] - cam_xy[0], point[1] - cam_xy[1], point[2] - height)
    zc = d[0] * f[0] + d[1] * f[1] + d[2] * f[2]
    if zc <= 1e-6:
        return None
    xc = d[0] * r[0] + d[1] * r[1] + d[2] * r[2]
    yc = d[0] * u_ax[0] + d[1] * u_ax[1] + d[2] * u_ax[2]
    u = IMAGE_W / 2.0 + FX * (xc / zc)
    v = IMAGE_H / 2.0 - FY * (yc / zc)
    return u, v, zc


def camera_xy(robot_xy, yaw):
    """World position of the camera given the robot's odom pose."""
    return (robot_xy[0] + CAM_FORWARD * math.cos(yaw),
            robot_xy[1] + CAM_FORWARD * math.sin(yaw))


def in_frame(point, robot_xy, yaw, margin=0.0, pitch_down=CAM_PITCH_DOWN,
             height=CAM_HEIGHT):
    """True when ``point`` lands inside the image, inset by ``margin``."""
    proj = project(point, camera_xy(robot_xy, yaw), yaw, pitch_down, height)
    if proj is None:
        return False
    u, v, _ = proj
    return (margin <= u <= IMAGE_W - margin
            and margin <= v <= IMAGE_H - margin)


def pixel_size(extent_m, point, robot_xy, yaw, f=FX):
    """Approximate on-screen width in pixels of an object of ``extent_m``."""
    proj = project(point, camera_xy(robot_xy, yaw), yaw)
    if proj is None:
        return 0.0
    return f * extent_m / proj[2]


def floor_hit(robot_xy, yaw, v_fraction=1.0, pitch_down=CAM_PITCH_DOWN,
              height=CAM_HEIGHT, cam=None):
    """Where the bottom (v_fraction=1) or top (0) edge of the frame hits z=0."""
    f, _r, up = _basis(yaw, pitch_down)
    v = (v_fraction * 2.0 - 1.0) * VCOV
    d = (f[0] + v * up[0], f[1] + v * up[1], f[2] + v * up[2])
    if d[2] >= -1e-9:
        return None
    t = -height / d[2]
    c = cam if cam else camera_xy(robot_xy, yaw)
    return (c[0] + d[0] * t, c[1] + d[1] * t)


def visible_z_range(distance, pitch_down=CAM_PITCH_DOWN, height=CAM_HEIGHT):
    """Height band visible at a given horizontal distance in front of the camera.

    The frame's bottom edge points ``pitch + vfov/2`` below horizontal and its
    top edge ``vfov/2 - pitch`` above (both positive at this camera pose, which
    is why nothing closer than ~1.5 m is fully visible: the near floor falls
    out of the bottom of the frame).
    """
    half_v = math.atan(VCOV)
    bottom = height - distance * math.tan(pitch_down + half_v)
    top = height + distance * math.tan(max(0.0, half_v - pitch_down))
    return max(0.0, bottom), top


def _verify():
    """Print the framing each waypoint actually produces."""
    import os
    import sys

    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import waypoints as wp

    print('camera: %.3f m high, %.3f m ahead, %.1f deg down, hfov %.1f deg'
          % (CAM_HEIGHT, CAM_FORWARD, math.degrees(CAM_PITCH_DOWN),
             math.degrees(HFOV)))
    print('vertical fov %.1f deg -> top edge %.1f deg above horizontal'
          % (2.0 * math.degrees(math.atan(VCOV)),
             math.degrees(math.atan(VCOV) - CAM_PITCH_DOWN)))
    print()

    for name, w in sorted(wp.WAYPOINTS.items()):
        rxy = (w['x'], w['y'])
        print('%-13s robot=(%.2f, %.2f) yaw=%.0f deg'
              % (name, w['x'], w['y'], math.degrees(w['yaw'])))
        ok = True
        for t in w['targets']:
            p = project(t, camera_xy(rxy, w['yaw']), w['yaw'])
            if p is None:
                print('    %-24s BEHIND CAMERA' % (t,))
                ok = False
                continue
            u, v, d = p
            inside = 0 <= u <= IMAGE_W and 0 <= v <= IMAGE_H
            ok = ok and inside
            print('    %-24s u=%3.0f v=%3.0f d=%.2f m  %s  %3.0f px per 10 cm'
                  % (t, u, v, d, 'in ' if inside else 'OUT', pixel_size(0.10, t, rxy, w['yaw'])))
        fh = floor_hit(rxy, w['yaw'], 1.0)
        print('    frame bottom reaches the floor at %s'
              % (('(%.2f, %.2f)' % fh) if fh else 'never (floor entirely in view)'))
        print('    =>', 'OK, whole surface in one frame' if ok else 'NEEDS WORK')
        print()


if __name__ == '__main__':
    _verify()
