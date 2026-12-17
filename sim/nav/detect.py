"""Check a captured frame against what the waypoint says should be there.

The waypoints do the hard work: each is chosen so a whole target surface is in
one frame, and ``waypoints.expect`` names the objects that surface carries. So
detection here is *verification*: project each known target into the frame and
measure how much of it matches the object's colour. Unsupervised blob hunting
would be worse - this scene's greys (cup, plate, fork, TV stand) are genuinely
hard to tell apart without knowing which object should be where.

Two things keep the projected window honest:

* the caller passes the robot pose *at capture time*. The controller stops
  within about 6 cm of the waypoint, which is ~40 px at this standoff, so the
  nominal waypoint pose is not precise enough to aim a 40 px window with.
* a small local search nudges the window, and reports the offset. A large
  offset means the predicted geometry is drifting from reality, which is worth
  surfacing rather than hiding.

Why colour and not a learned model: the scene is flat-shaded saturated
primaries on distinctly-coloured surfaces and the camera has no depth topic,
so this is the honest baseline. ``verify_frame`` is the seam to replace with
YOLO when the targets become real - keep the return shape and callers do not
change.

    python3 sim/nav/detect.py scan_kitchen.png --waypoint kitchen \\
        --pose -3.37 0.0 180
"""

import sys

import cv2
import numpy as np

import geometry as g
import waypoints as wp

# Object colours as rendered under the scene light, sampled from real frames.
# These are RGB, not the SDF literals - lighting shifts them.
PALETTE = {
    'apple':   (215, 80, 80),
    'toolbox': (151, 85, 66),
    'dog':     (116, 94, 68),
    'cushion': (149, 134, 62),
    'mug':     (146, 142, 71),
    'blanket': (96, 174, 194),
    'cup':     (206, 206, 206),
    'plate':   (230, 230, 230),
    'remote':  (57, 57, 57),
    'tv':      (21, 21, 37),
    'fork':    (181, 181, 186),
    'stand':   (129, 129, 129),
}

COLOUR_TOL = 30.0     # LAB distance counted as "this is the object"
MIN_HIT_FRAC = 0.18   # window must be at least this much object to count
WINDOW_EXTENT = 0.08  # metres of surface the sampled window should cover
SEARCH_PX = 36        # how far the window may slide to absorb pose error


def active_palette(palette=None):
    """The palette in force: an explicit dict, else ``ROBOT_PALETTE``, else PALETTE.

    The values in ``PALETTE`` above are *rendered sim* colours, sampled from
    real Gazebo frames under the scene light, not the SDF literals. They are
    therefore calibrated to flat-shaded primitives and will not transfer to
    real textures - that is a documented expectation, not a defect. This
    function is the supported override: ``ROBOT_PALETTE=/path/to/pal.txt``
    (a ``{"name": [r, g, b]}`` JSON file, same format as
    ``classify.merge_labels``) so a real scene can be recalibrated without
    editing this module.

    ``verify_frame`` still needs a *waypoint* to know where to look, so a
    recoloured palette is only useful on hardware once the waypoint targets
    and camera model are re-derived for the real furniture. See
    ``Docs/Hardware-Runbook.md``.
    """
    if palette is not None:
        return palette
    path = None
    try:
        import camera
        path = camera.palette_path()
    except ImportError:  # standalone use of detect.py with no sibling module
        import os
        path = (os.environ.get('ROBOT_PALETTE') or '').strip() or None
    if not path:
        return PALETTE
    import json
    with open(path) as f:
        extra = json.load(f)
    merged = dict(PALETTE)
    for name, rgb in extra.items():
        if len(rgb) != 3:
            raise ValueError('%s: expected [r, g, b], got %r' % (name, rgb))
        merged[name] = tuple(int(c) for c in rgb)
    return merged



def _lab(rgb):
    return cv2.cvtColor(np.uint8([[rgb]]), cv2.COLOR_RGB2LAB)[0, 0].astype(
        np.float32)


def _score(lab, name, u, v, half, tol, palette=None):
    """Fragment of a (2*half+1) square at (u, v) matching ``name``'s colour."""
    h, w = lab.shape[:2]
    x0 = int(round(u)) - half
    y0 = int(round(v)) - half
    x1, y1 = x0 + 2 * half + 1, y0 + 2 * half + 1
    if x0 < 0 or y0 < 0 or x1 > w or y1 > h:
        return None
    patch = lab[y0:y1, x0:x1].reshape(-1, 3)
    dist = np.linalg.norm(patch - _lab((palette or PALETTE)[name]), axis=1)
    return float((dist < tol).mean())


def _best_in(frame_lab, name, u, v, half, search, tol, palette=None):
    """Best colour match in a small neighbourhood; returns (frac, du, dv)."""
    if search <= 0:
        frac = _score(frame_lab, name, u, v, half, tol, palette)
        return (frac if frac is not None else 0.0), 0, 0
    best = (0.0, 0, 0)
    for dv in range(-search, search + 1, 4):
        for du in range(-search, search + 1, 4):
            frac = _score(frame_lab, name, u + du, v + dv, half, tol, palette)
            if frac is not None and frac > best[0]:
                best = (frac, du, dv)
    return best


def verify_frame(img_rgb, key, pose=None, tol=COLOUR_TOL,
                 min_frac=MIN_HIT_FRAC, search=SEARCH_PX, palette=None):
    """Check one frame against waypoint ``key``'s expected objects.

    ``pose`` is ``(x, y, yaw_rad)`` measured at capture time; it defaults to
    the waypoint's nominal pose, which is only good enough when the robot
    actually stopped on it. Returns one dict per target, in
    ``waypoints.expect`` order:

        name    the label the waypoint expects
        found   True when enough of the placed window matches the label
        frac    fraction of the window that matched
        centre  (u, v) where the window ended up, or None if off-frame
        offset  (du, dv) pixels the local search moved from the prediction
        bbox    (x0, y0, x1, y1) inspected, or None
    """
    w = wp.WAYPOINTS[key]
    x, y = (pose[0], pose[1]) if pose else (w['x'], w['y'])
    yaw = (pose[2] if pose and len(pose) > 2 and pose[2] is not None
           else w['yaw'])
    palette = active_palette(palette)
    lab = cv2.cvtColor(np.ascontiguousarray(img_rgb),
                       cv2.COLOR_RGB2LAB).astype(np.float32)
    out = []
    for target, name in zip(w['targets'], w['expect']):
        proj = g.project(target, g.camera_xy((x, y), yaw), yaw)
        if proj is None:
            out.append(dict(name=name, found=False, frac=0.0, centre=None,
                            offset=(0, 0), bbox=None))
            continue
        u, v, _depth = proj
        half = max(4, min(80, int(g.pixel_size(WINDOW_EXTENT, target,
                                               (x, y), yaw) / 2)))
        frac, du, dv = _best_in(lab, name, u, v, half, search, tol, palette)
        cu, cv_ = int(round(u)) + du, int(round(v)) + dv
        out.append(dict(
            name=name, found=frac >= min_frac, frac=frac,
            centre=(cu, cv_), offset=(du, dv),
            bbox=(cu - half, cv_ - half, cu + half + 1, cv_ + half + 1)))
    return out


def summarise(results):
    """One line per expected object, plus a found/total tally."""
    if not results:
        return '  no targets for this waypoint'
    lines = []
    for r in results:
        mark = 'OK  ' if r['found'] else 'MISS'
        lines.append('  %s %-9s match %3.0f%%'
                     % (mark, r['name'], 100.0 * r['frac']))
    found = sum(1 for r in results if r['found'])
    lines.append('  %d/%d objects found' % (found, len(results)))
    return '\n'.join(lines)


def _main(argv):
    args = list(argv)
    path = None
    if '--image' in args:
        i = args.index('--image')
        path = args[i + 1] if i + 1 < len(args) else None
        del args[i:i + 2]
    if path is None and args and not args[0].startswith('-'):
        path = args.pop(0)
    if not path:
        print('usage: detect.py FRAME.png --waypoint NAME [--pose X Y YAW_DEG]')
        print('   or: detect.py --image FRAME.png --waypoint NAME')
        return 2

    key = pose = None
    if '--waypoint' in args:
        i = args.index('--waypoint')
        key = args[i + 1] if i + 1 < len(args) else None
    if '--pose' in args:
        i = args.index('--pose')
        vals = args[i + 1:i + 4]
        if len(vals) == 3:
            pose = (float(vals[0]), float(vals[1]),
                    np.radians(float(vals[2])))
    if key is None:
        print('need --waypoint (one of: %s)' % ', '.join(wp.WAYPOINTS))
        return 2
    bgr = cv2.imread(path)
    if bgr is None:
        print('%s: cannot read' % path)
        return 2
    print(path)
    print(summarise(verify_frame(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB),
                                 key, pose)))
    return 0


if __name__ == '__main__':
    sys.exit(_main(sys.argv[1:]))