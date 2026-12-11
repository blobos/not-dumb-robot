"""Find and label objects in a frame, without being told which waypoint it is.

``detect.py`` answers "is what should be there actually there", which needs
a waypoint because it projects known world positions into the image. This
answers the other question - "what is in this picture" - so it works on any
frame: a live capture, a phone photo of a table, a PNG with no waypoint.

Method: segment by the palette in ``detect.PALETTE``, drop regions that are
obviously surface (a table top or floor band spanning the frame), and label
each remaining blob with the palette entry closest to its *median* colour.
Median,
not mean, because a blob at a grazing angle mixes object and surface.

Colour alone cannot separate some objects: ``cushion`` and ``mug`` are 7 LAB
apart, and ``cup``/``fork``/``plate`` are all neutral. Those are reported as a
*family* (``"cushion|mug"``) rather than guessed at. That is the honest limit
of this approach, and the reason ``detect.py`` verifies against a known
expectation instead: around a known waypoint the answer is unambiguous.

    python3 sim/nav/classify.py FRAME.png
    python3 sim/nav/classify.py f.png --expect cup plate --draw out.png
    python3 sim/nav/classify.py f.png --labels extra.json

``--labels extra.json`` merges ``{"name": [r, g, b], ...}`` into the palette,
so a new object can be tried without editing code. Sample the colour from a
frame with ``--sample U V``, which prints the RGB and LAB value under a pixel.
"""

import json
import sys

import cv2
import numpy as np

import detect as d

GROUP_TOL = 25.0     # LAB distance below which two labels are one family
SEG_TOL = 18.0       # LAB distance below which a pixel belongs to a label
MIN_AREA = 300       # px; smaller than the smallest target at the closest stop
MIN_SIDE = 8         # px; drops hairline slivers along frame edges
MIN_FILL = 0.45      # blob must fill this much of its bounding box
MAX_FRAC = 0.35      # blob larger than this fraction of the frame is surface
EDGE_BAND = 0.55     # a blob on an edge wider than this is background
EDGE_MIN_FILL = 0.7  # ...or on an edge and this sparse: a smear, not an object


def _lab(rgb):
    return d._lab(rgb)


def _same_object(a, b):
    """True when two blobs are two views of one object.

    Mask overlap is *not* a valid test within a family: the palette entries
    there are disjoint by construction (a pixel cannot be closer than
    ``SEG_TOL`` to two colours that are 25 LAB apart), so a plate lit unevenly
    yields a bright top blob and a dimmer side blob that never share a pixel
    yet are the same plate. Bounding-box containment is the honest test - one
    blob's centre inside the other's box, or heavy box overlap.
    """
    ax0, ay0, ax1, ay1 = a['bbox']
    bx0, by0, bx1, by1 = b['bbox']
    acx, acy = a['centre']
    bcx, bcy = b['centre']
    inside = (bx0 <= acx <= bx1 and by0 <= acy <= by1) or (
        ax0 <= bcx <= ax1 and ay0 <= bcy <= ay1)
    ix = max(0, min(ax1, bx1) - max(ax0, bx0))
    iy = max(0, min(ay1, by1) - max(ay0, by0))
    inter = ix * iy
    union = ((ax1 - ax0) * (ay1 - ay0) + (bx1 - bx0) * (by1 - by0) - inter)
    return inside or (union > 0 and inter / float(union) > 0.5)


def families(palette, tol=GROUP_TOL):
    """Map each label to the tuple of labels it is indistinguishable from."""
    names = list(palette)
    labs = {n: _lab(palette[n]) for n in names}
    parent = {n: n for n in names}

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if np.linalg.norm(labs[a] - labs[b]) < tol:
                ra, rb = find(a), find(b)
                if ra != rb:
                    parent[rb] = ra

    groups = {}
    for n in names:
        groups.setdefault(find(n), []).append(n)
    out = {}
    for members in groups.values():
        key = '|'.join(sorted(members))
        for n in members:
            out[n] = key
    return out


def _touches_edge(x, y, bw, bh, w, h):
    return x <= 1 or y <= 1 or x + bw >= w - 1 or y + bh >= h - 1


def _is_surface(x, y, bw, bh, w, h, fill):
    """Background, not an object.

    Two separate ideas, and conflating them loses the TV - which is a large
    object that happens to fill most of its frame:

    * big *and* reaching the frame edge is a wall, floor or table top bleeding
      into the object's colour (size alone is not enough - the TV is 43% of
      its frame and is a perfectly real object);
    * reaching an edge *and* being sparse is a smear along that edge.
    """
    if not _touches_edge(x, y, bw, bh, w, h):
        return False
    if bw > EDGE_BAND * w or bh > EDGE_BAND * h:
        return fill < EDGE_MIN_FILL or bw >= 0.98 * w or bh >= 0.98 * h
    return fill < EDGE_MIN_FILL


def classify(img_rgb, palette=None, tol=SEG_TOL, min_area=MIN_AREA,
             min_fill=MIN_FILL, max_frac=MAX_FRAC):
    """Objects found in ``img_rgb``, largest first.

    Each result is a dict:

        family  labels this blob could be, e.g. ``'cup|fork|plate'``
        label   closest single palette entry (may be arbitrary within family)
        dist    LAB distance from the blob's median colour to ``label``
        area    pixels
        centre  (u, v) of the blob's centroid
        bbox    (x0, y0, x1, y1)

    Empty when nothing survives the size/shape filters, which is the right
    answer for a frame of an empty room.
    """
    palette = palette or d.PALETTE
    fam = families(palette)
    names = list(palette)
    labs = np.array([_lab(palette[n]) for n in names], dtype=np.float32)
    lab = cv2.cvtColor(np.ascontiguousarray(img_rgb),
                       cv2.COLOR_RGB2LAB).astype(np.float32)
    h, w = lab.shape[:2]
    found = []
    for i, name in enumerate(names):
        mask = (np.linalg.norm(lab - labs[i], axis=2) < tol).astype(np.uint8)
        if not mask.any():
            continue
        n_comp, lbl, stats, cents = cv2.connectedComponentsWithStats(mask, 8)
        for j in range(1, n_comp):
            x, y, bw, bh, area = stats[j]
            if area < min_area:
                continue
            big = area > max_frac * w * h
            if big and _touches_edge(x, y, bw, bh, w, h):
                continue
            if bw < MIN_SIDE or bh < MIN_SIDE:
                continue
            if area / float(bw * bh) < min_fill:
                continue
            if _is_surface(x, y, bw, bh, w, h, area / float(bw * bh)):
                continue
            sel = lbl == j
            med = np.median(lab[sel], axis=0)
            dists = np.linalg.norm(labs - med, axis=1)
            k = int(np.argmin(dists))
            found.append(dict(
                family=fam[names[k]], label=names[k],
                dist=float(dists[k]), area=int(area),
                centre=(float(cents[j][0]), float(cents[j][1])),
                bbox=(int(x), int(y), int(x + bw), int(y + bh)),
                mask=sel))

    # The same object matches several neighbouring palette entries; and two
    # labels in one family produce the same blob twice. Keep the largest of
    # each overlapping family.
    found.sort(key=lambda r: (-r['area'], r['dist']))
    kept = []
    for cand in found:
        duplicate = False
        for other in kept:
            if cand['family'] == other['family'] and _same_object(cand, other):
                duplicate = True
                break
        if not duplicate:
            kept.append(cand)
    for r in kept:
        del r['mask']
    return kept


def summarise(found, expect=None, palette=None):
    """Human-readable report; ``expect`` turns it into a hit/miss check."""
    palette = palette or d.PALETTE
    lines = []
    if not found:
        lines.append('  nothing detected')
    for r in found:
        x0, y0, x1, y1 = r['bbox']
        lines.append('  %-18s %5d px at (%4d,%4d)-(%4d,%4d)'
                     % (r['family'], r['area'], x0, y0, x1, y1))
    if expect:
        seen = {r['family'] for r in found}
        fam = families(palette)
        hit = [e for e in expect if fam.get(e, e) in seen]
        miss = [e for e in expect if e not in hit]
        lines.append('  expected %d, found %d%s'
                     % (len(expect), len(hit), '' if not miss else
                        ' (missing: %s)' % ', '.join(miss)))
    return '\n'.join(lines)


def draw(img_rgb, found, expect=None, palette=None):
    """Copy of ``img_rgb`` with boxes and labels drawn on it."""
    palette = palette or d.PALETTE
    out = cv2.cvtColor(img_rgb, cv2.COLOR_RGB2BGR).copy()
    fam = families(palette)
    expected = {fam.get(e, e) for e in expect} if expect else None
    for r in found:
        x0, y0, x1, y1 = r['bbox']
        ok = expected is None or r['family'] in expected
        colour = (0, 180, 0) if ok else (0, 165, 255)
        cv2.rectangle(out, (x0, y0), (x1, y1), colour, 2)
        cv2.putText(out, r['family'], (x0, max(12, y0 - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, colour, 1, cv2.LINE_AA)
    return out


def merge_labels(palette, path):
    """Palette with ``{name: [r, g, b]}`` from ``path`` merged in."""
    with open(path) as f:
        extra = json.load(f)
    merged = dict(palette)
    for name, rgb in extra.items():
        if len(rgb) != 3:
            raise ValueError('%s: expected [r, g, b], got %r' % (name, rgb))
        merged[name] = tuple(int(c) for c in rgb)
    return merged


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
        print('usage: classify.py FRAME.png [--expect A B ...] '
              '[--labels extra.json] [--draw OUT.png]')
        return 2

    palette = d.PALETTE
    if '--labels' in args:
        i = args.index('--labels')
        palette = merge_labels(palette, args[i + 1])

    expect = None
    if '--expect' in args:
        i = args.index('--expect')
        expect = []
        for a in args[i + 1:]:
            if a.startswith('--'):
                break
            expect.append(a)

    bgr = cv2.imread(path)
    if bgr is None:
        print('%s: cannot read' % path)
        return 2
    img = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)

    if '--sample' in args:
        i = args.index('--sample')
        u, v = int(args[i + 1]), int(args[i + 2])
        patch = img[max(0, v - 2):v + 3, max(0, u - 2):u + 3].reshape(-1, 3)
        rgb = np.median(patch, axis=0).astype(int)
        lab = np.median(cv2.cvtColor(img, cv2.COLOR_RGB2LAB)
                        [max(0, v - 2):v + 3, max(0, u - 2):u + 3]
                        .reshape(-1, 3), axis=0)
        print('(%d, %d) RGB [%d, %d, %d]  LAB [%.0f, %.0f, %.0f]'
              % (u, v, rgb[0], rgb[1], rgb[2], lab[0], lab[1], lab[2]))
        return 0

    found = classify(img, palette)
    print(path)
    print(summarise(found, expect, palette))
    if '--draw' in args:
        i = args.index('--draw')
        cv2.imwrite(args[i + 1], draw(img, found, expect, palette))
        print('  wrote %s' % args[i + 1])
    return 0


if __name__ == '__main__':
    sys.exit(_main(sys.argv[1:]))
