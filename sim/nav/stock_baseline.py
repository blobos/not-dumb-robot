"""What stock COCO weights actually find in this scene, frame by frame.

This is the *before* half of the YOLO lane: it reproduces (or corrects) the
claim that stock ``yolo26n.pt`` is useless here, in this repository's own
terms, over the committed proof frames rather than over a hand-picked one.
Nothing in it is trained and nothing is estimated - every number printed was
produced by running the model on the committed PNGs.

    .venv-vision/bin/python sim/nav/stock_baseline.py
    .venv-vision/bin/python sim/nav/stock_baseline.py --conf 0.10 --json

The weights are downloaded once into ``sim/weights/`` (gitignored, ~5 MB) by
Ultralytics; ``--weights`` points it at any other ``.pt``.

Why a script rather than a one-off command: the report quotes a confidence to
three digits, and a figure typed into prose cannot be re-measured when the
weights, the frame or the threshold move. This prints what it measured, and
``--json`` makes the output diffable.
"""

import argparse
import glob
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
CAPTURES = os.environ.get('CAPTURES', os.path.join(HERE, '..', 'captures'))
WEIGHTS = os.path.join(HERE, '..', 'weights', 'yolo26n.pt')


def frames(captures=None):
    """The committed proof frames, plus anything else in ``captures``."""
    captures = captures or CAPTURES
    return sorted(p for p in glob.glob(os.path.join(captures, '*.png'))
                  if os.path.isfile(p))


def run(image_paths, weights=WEIGHTS, conf=0.25, device=None):
    """``[{image, detections: [{label, confidence, box}]}]``, quietly."""
    try:
        from ultralytics import YOLO
    except ImportError as exc:
        raise SystemExit('ultralytics is not installed in this interpreter: '
                         '%s\nuse .venv-vision/bin/python' % exc)
    os.makedirs(os.path.dirname(os.path.abspath(weights)), exist_ok=True)
    cwd = os.getcwd()
    model = None
    try:
        # Ultralytics downloads stock weights into the CWD; keep them with the
        # other downloaded artefacts instead of littering the caller's tree.
        os.chdir(os.path.dirname(os.path.abspath(weights)))
        model = YOLO(weights)
    finally:
        os.chdir(cwd)

    out = []
    for path in image_paths:
        res = model.predict(path, conf=conf, verbose=False, device=device)[0]
        dets = []
        for cls, score, box in zip(res.boxes.cls, res.boxes.conf,
                                   res.boxes.xyxy):
            dets.append(dict(
                label=model.names[int(cls)], confidence=round(float(score), 3),
                box=[round(float(v), 1) for v in box]))
        dets.sort(key=lambda d: -d['confidence'])
        out.append(dict(image=os.path.basename(path), detections=dets))
    return out


def summarise(results):
    lines = []
    for r in results:
        dets = r['detections']
        lines.append('%s: %d detection(s)' % (r['image'], len(dets)))
        for d in dets:
            lines.append('  %-14s %.3f  box %s'
                         % (d['label'], d['confidence'],
                            [round(v) for v in d['box']]))
    return '\n'.join(lines)


def _main(argv):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--weights', default=WEIGHTS)
    ap.add_argument('--captures', default=CAPTURES)
    ap.add_argument('--conf', type=float, default=0.25)
    ap.add_argument('--device', default=None,
                    help='cpu, 0, ... (default: let Ultralytics pick)')
    ap.add_argument('--json', action='store_true')
    args = ap.parse_args(argv)

    paths = frames(args.captures)
    if not paths:
        print('no frames in %s' % args.captures)
        return 2
    results = run(paths, args.weights, args.conf, args.device)
    print(json.dumps(results, indent=2) if args.json
          else summarise(results))
    return 0


if __name__ == '__main__':
    sys.exit(_main(sys.argv[1:]))
