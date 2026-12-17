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

# The scene's height envelope, as a rule rather than prose. The README's
# "0.45 m envelope" and the "0.25 m to 0.45 m usable band" were previously
# stated only in documentation, so nothing failed when a new object or
# waypoint broke them. They are constants here, checked by
# ``test_geometry.py`` against every waypoint target.
#
#   SCENE_MAX_HEIGHT  upper bound: above this, the camera cuts the object off.
#                     The camera tops out at 0.569 m and, at the scan pose,
#                     its top edge is only ~1.3 deg above horizontal.
#   SCENE_MAX_HEIGHT  upper bound, camera-derived: above this the camera cuts
#                     the object off. The camera tops out at 0.569 m and, at
#                     the scan pose, its top edge is only ~1.3 deg above
#                     horizontal. Every waypoint target honours it.
#
# There is deliberately no SCENE_MIN_HEIGHT constant. sim/README.md states a
# practical lower bound of ~0.25 m, and this scene does not obey it: the couch
# blanket's top is 0.240 m and the TV stand's is 0.220 m, and both verify in
# the committed proof frames (test_detect.py). The README's 0.25 m is an
# occlusion heuristic - "a low object may hide behind the near edge of the
# surface" - not a camera limit, so it cannot be expressed as one number and
# asserting it would fail the scene it was derived from. What *is* checkable is
# the camera's own answer, ``visible_z_range``, and a test pins every target
# against that instead. See Docs/Hardware-Runbook.md, row "0.45 m envelope".
SCENE_MAX_HEIGHT = 0.450

FX = IMAGE_W / (2.0 * math.tan(HFOV / 2.0))
FY = FX
VCOV = IMAGE_H / (2.0 * FY)  # tan(vfov / 2), square pixels
HCOV = math.tan(HFOV / 2.0)  # tan(hfov / 2)


def apply_camera_params(camera):
    """Rebind the module-level camera model from a plain dict. Returns the dict.

    The constants above are the *sim* camera, measured from ``/tf`` at the
    ``LOOK_DOWN`` arm pose. A real Dabai/USB camera has a different height,
    pitch, resolution and field of view, and the waypoints were solved against
    these numbers, so the honest way to run on hardware is to re-derive them -
    not to edit this file. Two supported routes:

    * re-run ``python3 sim/nav/geometry.py`` after editing the constants, when
      you are re-solving the waypoints offline (a code change, reviewed);
    * call this function at runtime with a measured dict, when the same code
      must run against either camera (``room_nav.py`` does, from env vars).

    ``camera`` keys, all optional - only what you pass changes:

        width, height   image size in px (``IMAGE_W``, ``IMAGE_H``)
        hfov            horizontal field of view in **radians** (``HFOV``)
        cam_height      camera height above the floor in m (``CAM_HEIGHT``)
        cam_forward     camera offset ahead of the odom origin in m
                        (``CAM_FORWARD``)
        pitch_down      downward pitch in **radians** (``CAM_PITCH_DOWN``)

    ``pitch_down_deg`` is accepted as a convenience and wins over
    ``pitch_down``. Derived values (``FX``, ``FY``, ``VCOV``, ``HCOV``) are
    recomputed. A partial dict leaves the untouched values alone, and passing
    nothing (or an empty dict) restores nothing - call the module-level
    ``reset_camera_params()`` for that.

    Returned dict is the *effective* model, so a caller can log exactly what
    the projection is using.
    """
    global IMAGE_W, IMAGE_H, HFOV, CAM_HEIGHT, CAM_FORWARD, CAM_PITCH_DOWN
    global FX, FY, VCOV, HCOV
    camera = camera or {}

    def _num(key, current):
        value = camera.get(key)
        return current if value is None else float(value)

    IMAGE_W = _num('width', IMAGE_W)
    IMAGE_H = _num('height', IMAGE_H)
    HFOV = _num('hfov', HFOV)
    CAM_HEIGHT = _num('cam_height', CAM_HEIGHT)
    CAM_FORWARD = _num('cam_forward', CAM_FORWARD)
    if camera.get('pitch_down_deg') is not None:
        CAM_PITCH_DOWN = math.radians(float(camera['pitch_down_deg']))
    else:
        CAM_PITCH_DOWN = _num('pitch_down', CAM_PITCH_DOWN)

    FX = IMAGE_W / (2.0 * math.tan(HFOV / 2.0))
    FY = FX
    VCOV = IMAGE_H / (2.0 * FY)
    HCOV = math.tan(HFOV / 2.0)
    return camera_params()


_SIM_CAMERA = None


def camera_params():
    """The camera model currently in force, as a plain dict."""
    return dict(width=IMAGE_W, height=IMAGE_H, hfov=HFOV,
                cam_height=CAM_HEIGHT, cam_forward=CAM_FORWARD,
                pitch_down=CAM_PITCH_DOWN)


def reset_camera_params():
    """Restore the measured sim camera (the values this module ships with)."""
    return apply_camera_params(dict(_SIM_CAMERA))


_SIM_CAMERA = camera_params()


def camera_from_env(environ=None):
    """Camera model from ``ROBOT_CAM_*`` env vars, or None when nothing is set.

    Read by ``room_nav.py`` so a hardware run is an environment change rather
    than a code edit. Every variable is optional; unset means "keep the sim
    value". Names and units match :func:`apply_camera_params`.

        ROBOT_CAM_WIDTH          px
        ROBOT_CAM_HEIGHT_PX      px  (named to avoid clashing with the
                                      metres-valued ROBOT_CAM_HEIGHT_M)
        ROBOT_CAM_HFOV_DEG       degrees
        ROBOT_CAM_HEIGHT_M       metres above the floor
        ROBOT_CAM_FORWARD_M      metres ahead of the odom origin
        ROBOT_CAM_PITCH_DOWN_DEG degrees
    """
    import os
    env = os.environ if environ is None else environ
    pairs = (
        ('width', 'ROBOT_CAM_WIDTH'),
        ('height', 'ROBOT_CAM_HEIGHT_PX'),
        ('cam_height', 'ROBOT_CAM_HEIGHT_M'),
        ('cam_forward', 'ROBOT_CAM_FORWARD_M'),
        ('pitch_down_deg', 'ROBOT_CAM_PITCH_DOWN_DEG'),
    )
    out = {}
    for key, var in pairs:
        raw = (env.get(var) or '').strip()
        if not raw:
            continue
        try:
            out[key] = float(raw)
        except ValueError:
            raise ValueError('%s=%r is not a number' % (var, raw))
    raw = (env.get('ROBOT_CAM_HFOV_DEG') or '').strip()
    if raw:
        try:
            out['hfov'] = math.radians(float(raw))
        except ValueError:
            raise ValueError('ROBOT_CAM_HFOV_DEG=%r is not a number' % raw)
    return out or None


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


def project(point, cam_xy, yaw, pitch_down=None, height=None):
    """Project a world point into pixel coordinates.

    ``pitch_down``/``height`` default to None rather than to ``CAM_PITCH_DOWN``
    / ``CAM_HEIGHT`` on purpose: a Python default is bound once at definition
    time, so binding the constants would freeze the *sim* camera into every
    call and silently ignore :func:`apply_camera_params`. None means "read the
    module value now", which is what a runtime camera override needs.

    Returns ``(u, v, depth)`` where u grows right and v grows down, or
    ``None`` when the point is behind the camera.
    """
    if pitch_down is None:
        pitch_down = CAM_PITCH_DOWN
    if height is None:
        height = CAM_HEIGHT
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


def in_frame(point, robot_xy, yaw, margin=0.0, pitch_down=None, height=None):
    """True when ``point`` lands inside the image, inset by ``margin``."""
    proj = project(point, camera_xy(robot_xy, yaw), yaw, pitch_down, height)
    if proj is None:
        return False
    u, v, _ = proj
    return (margin <= u <= IMAGE_W - margin
            and margin <= v <= IMAGE_H - margin)


def pixel_size(extent_m, point, robot_xy, yaw, f=None, pitch_down=None,
               height=None):
    """Approximate on-screen width in pixels of an object of ``extent_m``."""
    proj = project(point, camera_xy(robot_xy, yaw), yaw, pitch_down, height)
    if proj is None:
        return 0.0
    return (FX if f is None else f) * extent_m / proj[2]


def floor_hit(robot_xy, yaw, v_fraction=1.0, pitch_down=None, height=None,
              cam=None):
    """Where the bottom (v_fraction=1) or top (0) edge of the frame hits z=0."""
    if pitch_down is None:
        pitch_down = CAM_PITCH_DOWN
    if height is None:
        height = CAM_HEIGHT
    f, _r, up = _basis(yaw, pitch_down)
    v = (v_fraction * 2.0 - 1.0) * VCOV
    d = (f[0] + v * up[0], f[1] + v * up[1], f[2] + v * up[2])
    if d[2] >= -1e-9:
        return None
    t = -height / d[2]
    c = cam if cam else camera_xy(robot_xy, yaw)
    return (c[0] + d[0] * t, c[1] + d[1] * t)


def visible_z_range(distance, pitch_down=None, height=None):
    """Height band visible at a given horizontal distance in front of the camera.

    The frame's bottom edge points ``pitch + vfov/2`` below horizontal and its
    top edge ``vfov/2 - pitch`` above (both positive at this camera pose, which
    is why nothing closer than ~1.5 m is fully visible: the near floor falls
    out of the bottom of the frame).
    """
    if pitch_down is None:
        pitch_down = CAM_PITCH_DOWN
    if height is None:
        height = CAM_HEIGHT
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
