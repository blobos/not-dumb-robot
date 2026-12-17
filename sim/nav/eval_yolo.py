"""Score a trained detector on held-out frames, against the colour lane.

Three lanes, one set of frames:

* ``yolo`` - the trained detector, told nothing but the pixels;
* ``discovery`` - ``classify.classify``, also told nothing. This is the lane
  that merges the greys into ``cup|fork|plate``;
* ``verify`` - ``detect.verify_frame`` at the frame's *true* pose with the
  waypoint's ``expect`` list. This is what the robot ships, and it is told
  where to look, so it is a guided baseline. Comparing unguided YOLO to it
  would be flattering to nobody, so both baselines are reported.

Two different questions are kept apart on purpose, because conflating them is
how a detector gets credited for something it did not do:

* **found the region** - a predicted box, whatever it is called, overlaps the
  object's projected box at IoU >= 0.5. This is "the lane saw something there".
* **named it right** - the same, plus the class name matches. This is \"the
  lane knows what it is".

For the grey family (cup, fork, plate) the second number is the whole point: a
lane that says ``cup|fork|plate`` earns region credit and zero naming credit,
and a detector that calls the fork a plate is reported as wrong rather than
rounded up.

Ground truth is the projected box in the frame's YOLO label file, which
``gen_dataset.py`` produced from ``scene.py`` at a pose confirmed by Gazebo.
No hand annotation, and no model output is ever used as truth.

    .venv-vision/bin/python sim/nav/eval_yolo.py \\
        --dataset sim/datasets/heldout \\
        --weights sim/datasets/runs/home_yolo/weights/best.pt

Nothing is estimated. Frames with no pose in ``meta.jsonl`` are skipped and
counted, never guessed at.
"""

import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import scene  # noqa: E402

IOU_MATCH = 0.5

# The four kitchen objects, and the three the palette cannot separate.
KITCHEN = ['cup', 'plate', 'apple', 'fork']
GREY = ['cup', 'fork', 'plate']


def load_meta(dataset):
    """``stem -> {surface, room, pose_deg, boxes}`` from ``meta.jsonl``."""
    path = os.path.join(dataset, 'meta.jsonl')
    if not os.path.exists(path):
        return {}
    meta = {}
    with open(path) as f:
        for line in f:
            line = line.strip()
            if line:
                row = json.loads(line)
                meta[row['stem']] = row
    return meta


def load_gt(dataset):
    """``stem -> {class_name: [box, ...]}`` from the YOLO label files."""
    out = {}
    for group in ('train', 'val'):
        lab_dir = os.path.join(dataset, 'labels', group)
        if not os.path.isdir(lab_dir):
            continue
        for name in sorted(os.listdir(lab_dir)):
            if not name.endswith('.txt'):
                continue
            stem = os.path.splitext(name)[0]
            boxes = out.setdefault(stem, {})
            with open(os.path.join(lab_dir, name)) as f:
                for line in f:
                    parts = line.split()
                    if len(parts) != 5:
                        continue
                    cls = scene.CLASSES[int(parts[0])]
                    cx, cy, bw, bh = (float(v) for v in parts[1:])
                    # Normalised centre/size -> pixel corners. The image size
                    # is not needed for IoU if both boxes are normalised, so
                    # keep them normalised and render predictions the same way.
                    boxes.setdefault(cls, []).append(
                        (cx - bw / 2, cy - bh / 2, cx + bw / 2, cy + bh / 2))
    return out


def iou(a, b):
    ax0, ay0, ax1, ay1 = a
    bx0, by0, bx1, by1 = b
    ix = max(0.0, min(ax1, bx1) - max(ax0, bx0))
    iy = max(0.0, min(ay1, by1) - max(ay0, by0))
    inter = ix * iy
    area_a = max(0.0, ax1 - ax0) * max(0.0, ay1 - ay0)
    area_b = max(0.0, bx1 - bx0) * max(0.0, by1 - by0)
    union = area_a + area_b - inter
    return inter / union if union > 0 else 0.0


def match(pred, truth, iou_min=IOU_MATCH):
    """Greedy class-aware matching; returns (tp, fp, fn, per-class counts)."""
    per = {}
    for name in set(list(pred) + list(truth)):
        p = sorted(pred.get(name, []), key=lambda b: -iou_area(b))
        t = list(truth.get(name, []))
        used = [False] * len(t)
        tp = 0
        for box in p:
            best, best_iou = -1, iou_min
            for i, tbox in enumerate(t):
                if used[i]:
                    continue
                score = iou(box, tbox)
                if score >= best_iou:
                    best, best_iou = i, score
            if best >= 0:
                used[best] = True
                tp += 1
        per[name] = dict(tp=tp, pred=len(p), gt=len(t),
                         fp=len(p) - tp, fn=len(t) - tp)
    return per


def iou_area(box):
    return max(0.0, box[2] - box[0]) * max(0.0, box[3] - box[1])


def _normalise(box, w, h):
    return (box[0] / w, box[1] / h, box[2] / w, box[3] / h)


def detector_predictions(backend, img, gt_size):
    """``{class: [normalised box, ...]}`` from a :class:`detector.Detection` list."""
    w, h = gt_size
    pred = {}
    for det in backend(img):
        label = det.label.lower()
        # A trained model speaks the scene's own class names. A COCO model
        # does not; those classes are kept but will simply score 0, which is
        # the honest outcome of running the wrong model on these frames.
        pred.setdefault(label, []).append(_normalise(det.bbox, w, h))
    return pred


def colour_discovery(img, palette=None):
    """``{class_or_family: [box, ...]}`` from unsupervised palette blobs.

    Keyed by family (``cup|fork|plate``), because that is the identity this
    lane is willing to claim. Scored against single-class truth it can never
    earn a true positive for a grey object - which is the point being measured.
    """
    import classify
    w, h = img.shape[1], img.shape[0]
    out = {}
    for r in classify.classify(img, palette):
        out.setdefault(r['family'], []).append(_normalise(r['bbox'], w, h))
    return out


def colour_verify(img, surface, pose_deg):
    """``{class: [box]}`` from the guided colour lane, at the true pose."""
    import numpy as np

    import detect
    import waypoints as wp
    if surface not in wp.WAYPOINTS:
        return {}
    w, h = img.shape[1], img.shape[0]
    pose = (pose_deg[0], pose_deg[1], np.radians(pose_deg[2]))
    out = {}
    for r in detect.verify_frame(img, surface, pose):
        if r['found'] and r['bbox']:
            out.setdefault(r['name'], []).append(_normalise(r['bbox'], w, h))
    return out


def score(pred, truth):
    """Aggregate a per-class match into the numbers the report quotes."""
    per = match(pred, truth)
    tp = sum(v['tp'] for v in per.values())
    fp = sum(v['fp'] for v in per.values())
    fn = sum(v['fn'] for v in per.values())
    classes = {}
    for name, v in per.items():
        if v['gt'] == 0 and v['pred'] == 0:
            continue
        classes[name] = dict(
            gt=v['gt'], predicted=v['pred'], tp=v['tp'], fp=v['fp'], fn=v['fn'],
            precision=(round(v['tp'] / float(v['pred']), 3)
                       if v['pred'] else None),
            recall=(round(v['tp'] / float(v['gt']), 3) if v['gt'] else None))
    return dict(
        tp=tp, fp=fp, fn=fn,
        # micro-averaged over classes that appear in this frame set
        precision=round(tp / float(tp + fp), 3) if tp + fp else None,
        recall=round(tp / float(tp + fn), 3) if tp + fn else None,
        per_class=classes)


def region_hits(pred, truth):
    """Objects with *some* predicted box over them, whatever it is called.

    ``(found, total)``. This is the "did the lane see the thing" number, and it
    is what a robot needs before it needs a name. Family claims count here:
    saying ``cup|fork|plate`` does mean "there is a grey object there".
    """
    found = total = 0
    for name in truth:
        for tbox in truth[name]:
            total += 1
            if any(iou(pbox, tbox) >= IOU_MATCH
                   for pboxes in pred.values() for pbox in pboxes):
                found += 1
    return found, total


def grey_identity(pred, truth):
    """Does the lane name each grey object correctly, as a single class?

    Returns ``(correct, total, [(object, claimed, correct), ...])``. A family
    claim scores 0 by construction; so does a fork called a plate. This is the
    number that decides whether the trained model broke the family apart, and a
    negative answer here is the most valuable result the evaluation can give.
    """
    correct = total = 0
    detail = []
    for name in GREY:
        for tbox in truth.get(name, []):
            total += 1
            claim = None
            best = IOU_MATCH
            for other, pboxes in pred.items():
                for pbox in pboxes:
                    score_iou = iou(pbox, tbox)
                    if score_iou >= best:
                        claim, best = other, score_iou
            ok = claim == name
            correct += int(ok)
            detail.append(dict(object=name, claimed=claim, correct=ok))
    return correct, total, detail


def frame_paths(dataset, limit=None):
    """``[(stem, path)]`` for every labelled frame, sorted by stem."""
    out = []
    for group in ('train', 'val'):
        img_dir = os.path.join(dataset, 'images', group)
        if not os.path.isdir(img_dir):
            continue
        for name in sorted(os.listdir(img_dir)):
            if name.endswith('.png'):
                out.append((os.path.splitext(name)[0],
                            os.path.join(img_dir, name)))
    return out[:limit] if limit else out


def evaluate(dataset, weights, conf=0.25, device=None, limit=None,
             palette=None):
    """Run all three lanes over every frame; returns the JSON-ready report.

    Credit is summed over the whole set, not averaged over frames: a frame with
    one object must not weigh as much as a frame with four.
    """
    import cv2

    import detector

    meta = load_meta(dataset)
    truth_all = load_gt(dataset)
    backend = detector.YoloBackend(weights, conf=conf, device=device)

    lanes = ('yolo', 'discovery', 'verify')
    names = sorted(scene.CLASSES)
    # region = any box over the object; named = a box with the right class
    # over it; gt = how many of that class were in the evaluated frames.
    counted = {lane: {n: dict(region=0, named=0, gt=0) for n in names}
               for lane in lanes}
    kitchen = {lane: dict(frames=0, objects=0, gt_objects=0, per_frame=[])
               for lane in lanes}
    grey = {lane: dict(correct=0, total=0, claims={}) for lane in lanes}
    skipped = []

    pairs = frame_paths(dataset, limit)
    for stem, path in pairs:
        bgr = cv2.imread(path)
        if bgr is None:
            skipped.append(dict(stem=stem, why='unreadable'))
            continue
        img = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        h, w = img.shape[:2]
        truth = truth_all.get(stem)
        if not truth:
            skipped.append(dict(stem=stem, why='no label file'))
            continue
        row = meta.get(stem)
        preds = dict(
            yolo=detector_predictions(backend, img, (w, h)),
            discovery=colour_discovery(img, palette),
            verify=(colour_verify(img, row['surface'], row['pose'])
                    if row else None))

        for lane in lanes:
            pred = preds[lane]
            if pred is None:
                continue
            c = counted[lane]
            for name, boxes in truth.items():
                f, t = region_hits({name: boxes}, {name: boxes})
                c[name]['region'] += f
                c[name]['gt'] += t
            for name, v in score(pred, truth)['per_class'].items():
                if name in c:
                    c[name]['named'] += v['tp']

            correct, total, detail = grey_identity(pred, truth)
            grey[lane]['correct'] += correct
            grey[lane]['total'] += total
            for d in detail:
                key = '%s -> %s' % (d['object'], d['claimed'])
                grey[lane]['claims'][key] = (
                    grey[lane]['claims'].get(key, 0) + 1)

            if row and row['surface'] == 'kitchen':
                k = kitchen[lane]
                k['frames'] += 1
                hits = 0
                for name in KITCHEN:
                    hits += region_hits({name: pred.get(name, [])},
                                        {name: truth.get(name, [])})[0]
                k['objects'] += hits
                k['gt_objects'] += len(truth)
                k['per_frame'].append(
                    dict(stem=stem, found=hits, gt=len(truth),
                         labels={n: len(b) for n, b in pred.items()}))


    return dict(
        dataset=os.path.abspath(dataset),
        weights=os.path.abspath(weights),
        frames_evaluated=len(pairs) - len(skipped),
        frames_skipped=skipped,
        iou_match=IOU_MATCH, conf=conf,
        per_object=counted, grey_family=grey, kitchen=kitchen)


def summarise(report):
    """The table the README and report quote, printed from the numbers."""
    lines = ['%d frames  IoU %.2f  conf %.2f  (skipped %d)'
             % (report['frames_evaluated'], report['iou_match'],
                report['conf'], len(report['frames_skipped'])), '']
    lines.append('%-8s | %-19s | %-16s | %s'
                 % ('object', 'yolo region/named', 'discovery region',
                    'verify named'))
    for name in sorted(report['per_object']['yolo']):
        y = report['per_object']['yolo'][name]
        d = report['per_object']['discovery'][name]
        v = report['per_object']['verify'][name]
        if not y['gt']:
            continue
        lines.append('%-8s | %5d/%-5d %5d/%-5d | %5d/%-5d       | %d/%d'
                     % (name, y['region'], y['gt'], y['named'], y['gt'],
                        d['region'], d['gt'], v['named'], v['gt']))
    lines.append('')
    for lane in ('yolo', 'discovery', 'verify'):
        k = report['kitchen'][lane]
        if k['frames']:
            lines.append('kitchen (%d frames): %-9s found %d/%d objects'
                         % (k['frames'], lane, k['objects'], k['gt_objects']))
    lines.append('')
    for lane in ('yolo', 'discovery', 'verify'):
        g = report['grey_family'][lane]
        if g['total']:
            lines.append('grey named correctly %-9s %d/%d  claims %s'
                         % (lane, g['correct'], g['total'], g['claims']))
    return '\n'.join(lines)


def _main(argv):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--dataset', default=os.path.join(
        os.path.dirname(HERE), 'datasets', 'heldout'))
    ap.add_argument('--weights', default=os.path.join(
        os.path.dirname(HERE), 'datasets', 'runs', 'home_yolo', 'weights',
        'best.pt'))
    ap.add_argument('--conf', type=float, default=0.25)
    ap.add_argument('--device', default=None)
    ap.add_argument('--limit', type=int, default=None,
                    help='only the first N frames (a fast smoke run)')
    ap.add_argument('--out', help='write the full report here as JSON')
    args = ap.parse_args(argv)

    if not os.path.exists(args.weights):
        print('no weights at %s - train one first (sim/nav/train_yolo.py)'
              % args.weights)
        return 2
    report = evaluate(args.dataset, args.weights, args.conf, args.device,
                      args.limit)
    print(summarise(report))
    if args.out:
        with open(args.out, 'w') as f:
            json.dump(report, f, indent=2)
        print('\nreport -> %s' % args.out)
    return 0


if __name__ == '__main__':
    sys.exit(_main(sys.argv[1:]))


