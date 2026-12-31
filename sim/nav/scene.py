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

# Static furniture: the footprints a base must never be put *inside*. Same
# transcription of the SDF as OBJECTS above, but two dimensional and per
# collision box, because that is what decides whether a pose is legal:
#
#   centre   model pose (x, y) from the SDF
#   yaw      model yaw in degrees about +Z (SDF pose[5])
#   boxes    ((dx, dy), (hx, hy)) per collision box, in the model's frame
#
# One entry per box so the numbers stay the SDF's own: a chair is a seat and
# a backrest, and either one is enough to make a stance a teleport through
# furniture. ``footprint()`` turns them into world-space AABBs, and
# ``furniture_blockers()`` is the query ``grasp.required_stance`` uses.
#
# Anything sitting *on* furniture (tv on tv_stand, the dynamic items) is
# covered by the furniture's own footprint and is deliberately not repeated.
FURNITURE = {
    'dining_table': dict(centre=(-4.6, 0.0), yaw=0.0,
                         boxes=[((0.0, 0.0), (0.45, 0.60))]),   # top 0.9x1.2
    'chair_a': dict(centre=(-4.6, 0.9), yaw=-90.0,
                    boxes=[((0.0, 0.0), (0.20, 0.20)),        # seat 0.4x0.4
                           ((-0.18, 0.0), (0.02, 0.20))]),    # back 0.04x0.4
    'chair_b': dict(centre=(-4.6, -0.9), yaw=90.0,
                    boxes=[((0.0, 0.0), (0.20, 0.20)),
                           ((-0.18, 0.0), (0.02, 0.20))]),
    'couch': dict(centre=(4.5, -1.5), yaw=0.0,
                  boxes=[((0.0, 0.0), (0.70, 0.35))]),        # base 1.4x0.7
    'tv_stand': dict(centre=(4.5, 1.6), yaw=0.0,
                     boxes=[((0.0, 0.0), (0.45, 0.20))]),
    'base_console': dict(centre=(0.6, 1.78), yaw=0.0,
                         boxes=[((0.0, 0.0), (0.50, 0.17))]),
    'base_station': dict(centre=(-1.3, 1.3), yaw=0.0,
                         boxes=[((0.0, 0.0), (0.15, 0.10))]),
    'storage_crate': dict(centre=(-1.3, -1.3), yaw=0.0,
                          boxes=[((0.0, 0.0), (0.20, 0.20))]),
    'base_stool': dict(centre=(-0.5, 1.1), yaw=0.0,
                       boxes=[((0.0, 0.0), (0.16, 0.16))]),   # r 0.16
    # the room dividers (links of the ``walls`` model); the doorways are the
    # y -0.5..0.5 gaps, so a footprint test through a door passes
    'wall_dividers': dict(centre=(0.0, 0.0), yaw=0.0,
                          boxes=[((-2.0, -1.45), (0.03, 0.55)),
                                 ((-2.0, 1.45), (0.03, 0.55)),
                                 ((2.0, -1.45), (0.03, 0.55)),
                                 ((2.0, 1.45), (0.03, 0.55))]),
}

# Inner faces of the enclosing wall ring: the base may not stand outside these.
# wall_north/south sit at y +/-1.97 and wall_west/east at x +/-5.97, each 0.06
# thick, so the faces are 1.94 and 5.94. A base whose footprint is past one of
# them did not walk there - it was teleported through a wall - which is why
# furniture_blockers() reports the wall rather than only what it overlaps.
INTERIOR = dict(xmin=-5.94, xmax=5.94, ymin=-1.94, ymax=1.94)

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


def footprint(name):
    """World-space AABBs ((xmin, ymin, xmax, ymax), ...) for furniture *name*.

    Each collision box of the model is rotated by the model's yaw and reduced
    to the axis-aligned box that contains it. That is deliberately the
    *conservative* reduction: a chair yawed 90 deg is the same square as its
    own backrest's hull either way, and an AABB that is slightly too big can
    only reject a pose the real box might have allowed - never accept one it
    would have refused. The conservative direction is the one to fail in.
    """
    f = FURNITURE[name]
    cx, cy = f['centre']
    c = math.cos(math.radians(f.get('yaw', 0.0)))
    s = math.sin(math.radians(f.get('yaw', 0.0)))
    out = []
    for (dx, dy), (hx, hy) in f['boxes']:
        # box centre in world space, then the AABB half extents of a box
        # rotated by the model yaw
        wx = cx + dx * c - dy * s
        wy = cy + dx * s + dy * c
        ex = abs(hx * c) + abs(hy * s)
        ey = abs(hx * s) + abs(hy * c)
        out.append((round(wx - ex, 4), round(wy - ey, 4),
                    round(wx + ex, 4), round(wy + ey, 4)))
    return out


def furniture_blockers(x, y, half):
    """Names of the furniture a base footprint at (x, y) would stand inside.

    The footprint is the square of half-extent *half* centred on the base pose
    (``grasp.ROBOT_HALF``), so the test is the standard overlap of two
    axis-aligned boxes: the footprint overlaps a box when it is not strictly
    separated on either axis. An empty list means the pose is in free space.

    This is the source of truth for stance legality: ``grasp.required_stance``
    asks it for every candidate and refuses rather than teleporting the base
    into a chair. Both chairs, the table slab, the couch and the console are
    in ``FURNITURE`` (transcribed from ``home_3areas.sdf``), so a pose that
    overlaps any of them is reported by name.

    The enclosing wall ring is tested too (inner faces in ``INTERIOR``): a
    footprint that reaches past a wall was teleported through it, which is the
    same class of bug as landing inside a chair. The doorway gaps x=-2 and x=2
    at y -0.5..0.5 are in the divider boxes' gaps, so driving out through a
    door stays legal.
    """
    hits = []
    for name in sorted(FURNITURE):
        for xmin, ymin, xmax, ymax in footprint(name):
            if (x + half > xmin and x - half < xmax
                    and y + half > ymin and y - half < ymax):
                hits.append(name)
                break
    if x - half < INTERIOR['xmin'] or x + half > INTERIOR['xmax']:
        hits.append('wall_west_or_east')
    if y - half < INTERIOR['ymin'] or y + half > INTERIOR['ymax']:
        hits.append('wall_north_or_south')
    return hits
