"""The robot's world state: what an LLM/decision model is actually handed.

The proposal's pipeline is ``robot -> CV -> updated state -> Laya/Qwen``. This
is that "updated state", made concrete and JSON-serialisable so it can go
straight into a prompt or a function-call argument without further shaping.

Design notes that matter for a decision model:

* **Objects, not pixels.** Consumers get labels, confidence and a coarse
  where, never coordinates in image space. A 640x400 box means nothing to an
  LLM; "on the table, centre-left" does.
* **Families are carried, not hidden.** When the palette cannot separate a cup
  from a fork it reports ``cup|fork|plate``. Collapsing that to a guess would
  feed the LLM a confident lie, which is worse than an honest set - the model
  can choose to ask a clarifying question, which is exactly what the design
  calls for.
* **No memory.** Per the proposal the state is overwritten each inspection.
  This module holds one frame's worth and nothing else.

    python3 sim/nav/state.py capture.png --room kitchen
    python3 sim/nav/state.py capture.png --room kitchen --json
"""

import argparse
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import detector  # noqa: E402

# Coarse horizontal position, by where the box centre falls in the frame.
# Deliberately 3 buckets: more would imply a precision this camera/geometry
# pair does not have when the robot is not exactly on a waypoint.
BANDS = ('left', 'centre', 'right')


def _band(u, width):
    if u < width / 3.0:
        return 'left'
    if u < 2.0 * width / 3.0:
        return 'centre'
    return 'right'


def build(frame, room=None, detections=None, min_confidence=0.0,
          expect=None, palette=None, backend='palette', weights=None,
          device=None):
    """State dict for one inspection.

    ``frame`` is an RGB array, ``detections`` the output of
    :func:`detector.detect`. Either pass detections in or name a ``backend``;
    the default is ``'palette'`` because that lane needs nothing installed, and
    ``backend='yolo'`` (with ``weights``) raises
    :class:`detector.BackendUnavailable` when the model is missing rather than
    silently producing an empty state. The result is plain JSON types all the
    way down and has the *same shape* whichever backend produced it.

    ``expect`` is the waypoint's list of objects that should be on this
    surface. Discovery alone can miss one that is genuinely there - at some
    standoffs the grey cup merges into the grey wall, and unsupervised
    classification cannot pull it out while ``detect.py`` verifies it at 100%
    because it is told where to look. Silently dropping it would hand a
    decision model a false "the cup is gone", so when ``expect`` is given the
    result also reports ``missing``: expected objects nothing was found for.
    Missing is a prompt to look closer or change viewpoint, not a claim of
    absence.

    ``expect`` is counted per *object*, not per verification window. A
    waypoint may repeat a name for several windows of one object
    (``living_tv`` lists ``tv`` three times for the screen's top, left and
    right), and counting those as three expected objects made a scan that
    verified every window report its own TV as missing twice
    ("tv (2 of 3 not seen)"). Verification keeps the per-window list; the
    state is about what is present, so each name counts once.
    """
    expect = list(dict.fromkeys(expect)) if expect else None
    h, w = frame.shape[:2]
    dets = detector.detect(frame, backend=backend, palette=palette,
                           weights=weights, device=device) \
        if detections is None else detections
    objects = []
    for det in dets:
        if det.confidence < min_confidence:
            continue
        objects.append(dict(
            label=det.label,
            # The set the label could be, when the backend is honest about it.
            # A trained class is a single label, so `possible` is one name.
            possible=det.family.split('|') if '|' in det.family
            else [det.label],
            confidence=round(det.confidence, 2),
            position=dict(where=_band(det.centre[0], w),
                          up_down=('upper' if det.centre[1] < h / 2.0
                                   else 'lower')),
            source=det.source,
        ))

    # Most confident first, so a token-limited prompt still sees the best.
    objects.sort(key=lambda o: -o['confidence'])

    missing = _missing(objects, expect, palette)

    return dict(
        room=room,
        object_count=len(objects),
        objects=objects,
        # Labels the model may reason about even when it is unsure which.
        labels=sorted({lab for o in objects for lab in o['possible']}),
        expected=sorted(expect) if expect else None,
        missing=missing,
        summary=_summary(room, objects, missing),
        source=_source(objects),
        at=time.strftime('%Y-%m-%dT%H:%M:%S'),
    )


def _source(objects):
    """Which lane produced this state (``'palette'`` / ``'yolo'`` / None).

    Read from the objects rather than from a parameter: the frame's own
    detections are the truth about where they came from, and a caller that
    passed ``detections=`` never named a backend at all.
    """
    if not objects:
        return None
    names = sorted({o['source'] for o in objects if o.get('source')})
    return names[0] if len(names) == 1 else 'mixed'



def _missing(objects, expect, palette=None):
    """Expected objects with nothing found for them, counted per family.

    A plain "is this label in the results" test is too generous: the grey
    family is ``{cup, fork, plate}``, so a plate in the results would make a
    missing cup look present.

    Naming one object is worse in the other direction. If two of three grey
    objects are visible, the classifier genuinely cannot say *which* one is
    hidden - and saying "fork missing" would be a confident lie. So the
    shortfall is reported per family: honest about the count, silent about the
    identity, which leaves the decision model free to ask or look again.
    """
    if not expect:
        return []
    palette = palette or detector.classify.d.PALETTE
    fam = detector.classify.families(palette)
    seen = {}
    for o in objects:
        if isinstance(o, dict):
            label, possible = o['label'], o['possible']
        else:  # a detector.Detection, e.g. straight from the backend
            label, possible = o.label, o.family.split('|')
        key = fam.get(label, '|'.join(sorted(possible)))
        seen[key] = seen.get(key, 0) + 1

    wanted = {}
    for name in expect:
        key = fam.get(name, name)
        wanted[key] = wanted.get(key, 0) + 1

    missing = []
    for key, n_want in wanted.items():
        n_seen = seen.get(key, 0)
        if n_seen >= n_want:
            continue
        if n_want == 1:
            missing.append(key)
        else:
            missing.append('%s (%d of %d not seen)'
                           % (key, n_want - n_seen, n_want))
    return missing


def _summary(room, objects, missing=None):
    """One sentence, the form the proposal's Laya step wants."""
    place = 'the %s' % room if room else 'view'
    if not objects:
        text = 'no objects recognised in %s' % place
    else:
        parts = []
        for o in objects:
            if len(o['possible']) > 1:
                parts.append('%s (%s)' % (o['position']['where'],
                                          ' or '.join(o['possible'])))
            else:
                parts.append('%s %s' % (o['position']['where'], o['label']))
        text = 'in %s: %s' % (place, ', '.join(parts))
    if missing:
        text += '; not seen though expected: %s' % ', '.join(missing)
    return text


def prompt(state):
    """A compact natural-language rendering, for LLMs without JSON tooling."""
    lines = ['Room: %s' % (state.get('room') or 'unknown')]
    if not state['objects']:
        lines.append('No objects were recognised.')
    for o in state['objects']:
        what = ' or '.join(o['possible']) if len(o['possible']) > 1 \
            else o['label']
        lines.append('- %s, %s%s, %.0f%% confident'
                     % (what, o['position']['where'],
                        ', ' + o['position']['up_down'],
                        100 * o['confidence']))
    for name in state.get('missing') or []:
        lines.append('- NOT SEEN: %s' % name)
    return '\n'.join(lines)


def _main(argv):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('image')
    ap.add_argument('--room', help='which environment this is')
    ap.add_argument('--backend', default='palette')
    ap.add_argument('--weights', help='path to .pt for --backend yolo')
    ap.add_argument('--conf', type=float, default=0.25)
    ap.add_argument('--min-confidence', type=float, default=0.0)
    ap.add_argument('--expect', nargs='*',
                    help='objects that should be present; reports missing')
    ap.add_argument('--json', action='store_true',
                    help='emit JSON instead of prose')
    ap.add_argument('--draw', help='write an annotated copy here')
    args = ap.parse_args(argv)

    import cv2
    bgr = cv2.imread(args.image)
    if bgr is None:
        print('%s: cannot read' % args.image)
        return 2
    frame = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)

    try:
        dets = detector.detect(frame, backend=args.backend,
                               weights=args.weights, conf=args.conf)
    except detector.BackendUnavailable as exc:
        print('backend %r unavailable: %s' % (args.backend, exc))
        return 3

    st = build(frame, room=args.room, detections=dets,
               min_confidence=args.min_confidence, expect=args.expect)
    print(json.dumps(st, indent=2) if args.json else prompt(st))

    if args.draw:
        out = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR).copy()
        for det in dets:
            x0, y0, x1, y1 = det.bbox
            cv2.rectangle(out, (x0, y0), (x1, y1), (0, 200, 0), 2)
            cv2.putText(out, det.label, (x0, max(12, y0 - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 200, 0), 1,
                        cv2.LINE_AA)
        cv2.imwrite(args.draw, out)
        print('wrote %s' % args.draw)
    return 0


if __name__ == '__main__':
    sys.exit(_main(sys.argv[1:]))
