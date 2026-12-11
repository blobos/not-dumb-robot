"""Turn a captured frame into a YOLO label file, using the scene's geometry.

The circles here are the reason a real detector is possible at all: the sim
knows exactly where every object is, so a frame plus the robot pose at capture
time is a *labelled* frame. No hand-annotation, and the boxes are pixel-exact
because ``geometry.project`` was checked against the rendered frames.

YOLO label format, one line per object::

    <class> <cx> <cy> <w> <h>      all normalised to 0..1

Usage, once the pose of the capture is known:

    python3 sim/nav/label.py scan_kitchen.png -o labels/ \\
        --pose -3.37 0.0 180

Objects entirely outside the frame are skipped; partial ones are clipped to
the frame (with the visible part's box, which is what a detector can learn
from). ``--draw`` writes a copy with the boxes on it so the labels can be
eyeballed in one look rather than trusted.
"""

import argparse
import math
import os
import sys

import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import geometry as g  # noqa: E402
import scene  # noqa: E402

MIN_VISIBLE = 0.35  # skip objects with less than this much of them in frame


def boxes(img_w, img_h, pose, names=None, min_visible=MIN_VISIBLE):
    """``name -> (x0, y0, x1, y1)`` pixel box for everything in view.

    ``pose`` is ``(x, y, yaw)`` with yaw in radians - the same tuple the node
    carries as ``self.pose``. The box is the axis-aligned hull of the projected
    corners clipped to the image, and an object is only kept when at least
    ``min_visible`` of its box actually lands inside the frame: a 3-px sliver
    at the edge teaches a detector nothing and is worse than no label.
    """
    x, y, yaw = pose
    cam = g.camera_xy((x, y), yaw)
    out = {}
    for name in (names or scene.CLASSES):
        pts = []
        for p in scene.corners(name):
            proj = g.project(p, cam, yaw)
            if proj is not None:
                pts.append(proj[:2])
        if len(pts) < 2:
            continue
        us = [p[0] for p in pts]
        vs = [p[1] for p in pts]
        full_w = max(us) - min(us)
        full_h = max(vs) - min(vs)
        if full_w <= 1 or full_h <= 1:
            continue
        x0, x1 = max(0.0, min(us)), min(float(img_w), max(us))
        y0, y1 = max(0.0, min(vs)), min(float(img_h), max(vs))
        if x1 - x0 <= 1 or y1 - y0 <= 1:
            continue
        seen = ((x1 - x0) * (y1 - y0)) / (full_w * full_h)
        if seen < min_visible:
            continue
        out[name] = (x0, y0, x1, y1)
    return out


def to_yolo(boxes_map, img_w, img_h):
    """Label lines, one per box, in the order of ``scene.CLASSES``."""
    lines = []
    for name in scene.CLASSES:
        if name not in boxes_map:
            continue
        x0, y0, x1, y1 = boxes_map[name]
        cx = (x0 + x1) / 2.0 / img_w
        cy = (y0 + y1) / 2.0 / img_h
        bw = (x1 - x0) / img_w
        bh = (y1 - y0) / img_h
        lines.append('%d %.6f %.6f %.6f %.6f'
                     % (scene.CLASS_INDEX[name], cx, cy, bw, bh))
    return lines


def draw(img_rgb, boxes_map):
    """Copy of the frame with the projected boxes drawn on it."""
    out = cv2.cvtColor(img_rgb, cv2.COLOR_RGB2BGR).copy()
    for name, (x0, y0, x1, y1) in sorted(boxes_map.items()):
        cv2.rectangle(out, (int(x0), int(y0)), (int(x1), int(y1)),
                      (0, 200, 0), 2)
        cv2.putText(out, name, (int(x0), max(12, int(y0) - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 200, 0), 1,
                    cv2.LINE_AA)
    return out


def _main(argv):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('image', help='captured frame')
    ap.add_argument('--pose', nargs=3, type=float, required=True,
                    metavar=('X', 'Y', 'YAW_DEG'),
                    help='robot pose when the frame was taken')
    ap.add_argument('-o', '--out-dir', help='where to write the .txt label')
    ap.add_argument('--draw', help='write an annotated copy here')
    args = ap.parse_args(argv)

    bgr = cv2.imread(args.image)
    if bgr is None:
        print('%s: cannot read' % args.image)
        return 2
    img = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    h, w = img.shape[:2]

    pose = (args.pose[0], args.pose[1], math.radians(args.pose[2]))
    found = boxes(w, h, pose)
    lines = to_yolo(found, w, h)

    print('%s  %dx%d  %d object(s)' % (args.image, w, h, len(found)))
    for name, b in sorted(found.items()):
        print('  %-8s (%4d,%4d)-(%4d,%4d)'
              % (name, b[0], b[1], b[2], b[3]))

    if args.out_dir:
        os.makedirs(args.out_dir, exist_ok=True)
        stem = os.path.splitext(os.path.basename(args.image))[0]
        path = os.path.join(args.out_dir, stem + '.txt')
        with open(path, 'w') as f:
            f.write('\n'.join(lines) + ('\n' if lines else ''))
        print('  wrote %s' % path)
    else:
        print('\n'.join(lines))

    if args.draw:
        cv2.imwrite(args.draw, draw(img, found))
        print('  wrote %s' % args.draw)
    return 0


if __name__ == '__main__':
    sys.exit(_main(sys.argv[1:]))
