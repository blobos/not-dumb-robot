"""Ground truth for the 3-area home scene: where every object really is.

This is a transcription of ``sim/worlds/home_3areas.sdf``, not a guess. Boxes
are given as centre plus *half* extents so the eight corners can be rotated and
projected, which is what ``label.py`` needs to turn a captured frame into a
YOLO label with no human in the loop.

Keeping it here (rather than parsing the SDF at runtime) is deliberate: the
nav package is copied into the container without the world file, and the
training pipeline should be reproducible against a fixed, reviewed table. If
you move something in the SDF, change it here too - ``test_scene.py`` checks
this table against the world file and fails when they drift apart.

Sizes are the SDF collision geometry. Rotation is degrees about +Z, matching
the SDF's ``<pose> x y z roll pitch yaw``.
"""

import math

# name -> centre (x, y, z), half extents (hx, hy, hz), yaw in degrees, shape.
# The names are the same keys as ``detect.PALETTE`` and the ``expect`` lists
# in ``waypoints.py``, so a label produced here needs no translation.
# ``shape`` matters for labels: the projected hull of a *box* footprint is
# exact, but using a square footprint for a cylinder overstates it (the corners
# stick out past the real silhouette), so round objects are sampled as a ring.
OBJECTS = {
    # ---- kitchen: interchangeable table items, table top z=0.28 ----
    'cup': dict(centre=(-4.62, 0.42, 0.32), half=(0.035, 0.035, 0.04),
                yaw=0.0, shape='cylinder'),
    'plate': dict(centre=(-4.62, 0.14, 0.29), half=(0.10, 0.10, 0.01),
                  yaw=0.0, shape='cylinder'),
    'apple': dict(centre=(-4.62, -0.14, 0.325), half=(0.045, 0.045, 0.045),
                  yaw=0.0, shape='sphere'),
    'fork': dict(centre=(-4.62, -0.42, 0.2875), half=(0.0125, 0.075, 0.0075),
                 yaw=0.0),
    # ---- base / console ----
    'toolbox': dict(centre=(0.38, 1.78, 0.35), half=(0.10, 0.07, 0.05),
                    yaw=0.0),
    'mug': dict(centre=(0.85, 1.78, 0.345), half=(0.045, 0.045, 0.045),
                yaw=0.0, shape='cylinder'),
    # ---- living room: couch ----
    'remote': dict(centre=(4.0, -1.45, 0.2325), half=(0.025, 0.08, 0.0125),
                   yaw=11.46),   # SDF 0.2 rad
    'cushion': dict(centre=(4.35, -1.5, 0.27), half=(0.13, 0.13, 0.05),
                    yaw=0.0),
    'dog': dict(centre=(4.705, -1.45, 0.28), half=(0.11, 0.065, 0.06),
                yaw=17.19),       # SDF 0.3 rad; x was 4.72 until the
                                  # footprint overlap with blanket (above)
                                  # had to go once both became dynamic
    'blanket': dict(centre=(5.0, -1.5, 0.235), half=(0.17, 0.15, 0.015),
                    yaw=0.0),
    # ---- living room: TV ----
    'tv': dict(centre=(4.5, 1.6, 0.32), half=(0.30, 0.02, 0.10), yaw=0.0),
    'stand': dict(centre=(4.5, 1.6, 0.10), half=(0.45, 0.20, 0.10), yaw=0.0),
}

# Stable class order: the integer a YOLO label file stores for each name.
CLASSES = sorted(OBJECTS)
CLASS_INDEX = {name: i for i, name in enumerate(CLASSES)}


RING_STEPS = 16  # footprint samples used for round objects


def corners(name):
    """World-space points whose hull bounds the object's silhouette.

    Boxes contribute their eight corners. A cylinder contributes two rings and
    a sphere two horizontal rings as well, since their silhouette is round -
    sampling the real outline is what keeps a label tight instead of a
    rectangle drawn around a circle's bounding square.
    """
    o = OBJECTS[name]
    cx, cy, cz = o['centre']
    hx, hy, hz = o['half']
    c, s = math.cos(math.radians(o['yaw'])), math.sin(math.radians(o['yaw']))
    shape = o.get('shape', 'box')

    if shape == 'box':
        offsets = [(sx * hx, sy * hy, sz * hz)
                   for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
    else:
        # Radius per axis: an ellipsoid keeps hx/hy distinct, a cylinder uses
        # hz as its half height.
        offsets = []
        for k in range(RING_STEPS):
            t = 2.0 * math.pi * k / RING_STEPS
            ex, ey = hx * math.cos(t), hy * math.sin(t)
            for ez in ((-hz, hz) if shape != 'sphere' else (-hz, 0.0, hz)):
                offsets.append((ex, ey, ez))
        if shape == 'sphere':
            offsets = [p for p in offsets if p[2] != 0.0]

    return [(cx + dx * c - dy * s, cy + dx * s + dy * c, cz + dz)
            for dx, dy, dz in offsets]
