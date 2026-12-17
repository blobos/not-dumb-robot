"""One detection interface, two backends, so the caller never cares which.

The state pipeline (``state.py``) needs "what is in this frame" as a uniform
list of detections. Today that comes from palette segmentation; when a trained
model exists it comes from YOLO. Both return the same :class:`Detection`, so
swapping backends is a flag, not a rewrite of everything downstream.

Honest status of each backend on this project:

``palette``
    Works now, on the flat-shaded sim. Groups indistinguishable colours into a
    family (``cup|fork|plate``) and says so, rather than guessing.

``yolo``
    Runs *any* Ultralytics weights you point it at, including a custom model
    trained from ``gen_dataset.py`` (``sim/nav/train_yolo.py``). Untrained COCO
    weights are useless here - stock ``yolo26n.pt`` on the committed kitchen
    frame reports one wrong box, "sports ball", because the scene is
    flat-shaded primitives it never saw (measured by
    ``sim/nav/stock_baseline.py``). Without Ultralytics installed *or* without
    loadable weights it raises :class:`BackendUnavailable` rather than silently
    returning nothing, so a missing install cannot look like "the room is
    empty".
"""

import os

import numpy as np

import classify

# Classes the current palette can produce, in a stable order.
PALETTE_LABELS = sorted(classify.d.PALETTE)


class BackendUnavailable(RuntimeError):
    """The requested backend cannot run here (missing package or weights)."""


class Detection(object):
    """One object: a label, how sure, and where.

    ``family`` is the honest lower bound on the label - the set of palette
    entries this colour cannot be told apart from. For YOLO a trained class
    *is* the label, so family equals label. Consumers that only need to know
    "something cup-like is on the table" read ``family``; consumers that want
    the best guess read ``label``.
    """

    __slots__ = ('label', 'family', 'confidence', 'bbox', 'source')

    def __init__(self, label, confidence, bbox, family=None,
                 source='palette'):
        self.label = label
        self.family = family or label
        self.confidence = float(confidence)
        self.bbox = tuple(int(round(v)) for v in bbox)
        self.source = source

    @property
    def centre(self):
        x0, y0, x1, y1 = self.bbox
        return ((x0 + x1) / 2.0, (y0 + y1) / 2.0)

    @property
    def area(self):
        x0, y0, x1, y1 = self.bbox
        return max(0, x1 - x0) * max(0, y1 - y0)

    def as_dict(self):
        return dict(label=self.label, family=self.family,
                    confidence=round(self.confidence, 3),
                    box=list(self.bbox),
                    centre=[round(self.centre[0], 1),
                            round(self.centre[1], 1)])

    def __repr__(self):
        return 'Detection(%s %.2f %s)' % (self.label, self.confidence,
                                          self.bbox)


def detect_palette(img_rgb, palette=None, expect=None):
    """Palette segmentation, mapped onto :class:`Detection`."""
    found = classify.classify(img_rgb, palette)
    out = []
    for r in found:
        # Confidence from colour agreement: a blob whose median is right on a
        # palette entry is a stronger call than one at the edge of the radius.
        conf = max(0.0, 1.0 - r['dist'] / classify.SEG_TOL)
        out.append(Detection(r['label'], conf, r['bbox'],
                             family=r['family'], source='palette'))
    return out


class YoloBackend(object):
    """Lazy Ultralytics wrapper; loads weights once, reuses the model.

    ``weights`` may be a stock checkpoint or one produced by
    ``sim/nav/train_yolo.py``. Both missing files and unloadable files raise
    :class:`BackendUnavailable`: a caller that asked for YOLO must never be
    handed an empty list because the install or the checkpoint went away.
    """

    def __init__(self, weights, conf=0.25, device=None):
        try:
            from ultralytics import YOLO
        except ImportError as exc:
            raise BackendUnavailable(
                'ultralytics is not installed; train/download a model or use '
                'the palette backend (pip install ultralytics)') from exc
        if not weights:
            raise BackendUnavailable('backend=yolo needs weights=<path.pt>')
        if not os.path.isfile(weights):
            raise BackendUnavailable(
                'YOLO weights not found: %s (train one with '
                'sim/nav/train_yolo.py, or use the palette backend)'
                % weights)
        try:
            self._model = YOLO(weights)
        except Exception as exc:  # a truncated or non-model file
            raise BackendUnavailable(
                'could not load YOLO weights %s: %s' % (weights, exc)) from exc
        self.conf = conf
        self.device = device
        self.names = self._model.names

    def __call__(self, img_rgb):
        res = self._model.predict(np.ascontiguousarray(img_rgb),
                                  conf=self.conf, verbose=False,
                                  device=self.device)[0]
        out = []
        for cls, score, box in zip(res.boxes.cls, res.boxes.conf,
                                   res.boxes.xyxy):
            out.append(Detection(self.names[int(cls)], float(score),
                                 [float(v) for v in box], source='yolo'))
        return out


def detect(img_rgb, backend='palette', palette=None, weights=None,
           conf=0.25, device=None):
    """Detections in ``img_rgb`` using the named backend.

    ``backend='palette'`` is the default because it needs nothing installed.
    ``backend='yolo'`` needs ``weights`` (or ``$ROBOT_YOLO_WEIGHTS``) and raises
    :class:`BackendUnavailable` when Ultralytics or the weights are missing.
    """
    if backend == 'palette':
        return detect_palette(img_rgb, palette)
    if backend == 'yolo':
        weights = weights or os.environ.get('ROBOT_YOLO_WEIGHTS')
        return YoloBackend(weights, conf=conf, device=device)(img_rgb)
    raise ValueError('unknown backend %r (use palette or yolo)' % (backend,))

