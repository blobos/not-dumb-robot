"""Backend parity and availability, without needing weights or a GPU.

Two properties are pinned here, and neither needs a trained checkpoint:

1. **A missing model is an error, not an empty room.** ``backend='yolo'`` with
   no ``weights``, weights that do not exist, and weights that are not a model
   file must all raise :class:`detector.BackendUnavailable`. Returning ``[]``
   would be indistinguishable from "nothing is here" to a decision model, and
   that is the worst failure this pipeline can have.

2. **The state shape does not depend on the backend.** ``state.build`` must
   produce the same keys and the same per-object keys for a canned detection
   from either lane, so anything downstream (Laya, Qwen, the JSON consumer)
   never has to care which one ran. The values differ - that is the point of
   the whole exercise - but the shape may not.

Run with the plain host interpreter or pytest::

    python3 sim/nav/test_detector_backends.py
    .venv/bin/python -m pytest sim/nav/test_detector_backends.py -q

The two tests that need real weights skip cleanly when the checkpoint is
absent, so this file is always runnable on a fresh clone.
"""

import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import detector  # noqa: E402
import state  # noqa: E402

# A checkpoint, if one has been trained on this machine. Gitignored, so its
# absence is the normal case on a fresh clone - hence the skip, not a failure.
TRAINED = os.environ.get(
    'ROBOT_YOLO_WEIGHTS',
    os.path.join(HERE, '..', 'datasets', 'runs', 'home_yolo', 'weights',
                 'best.pt'))
STOCK = os.path.join(HERE, '..', 'weights', 'yolo26n.pt')

FRAME = np.zeros((400, 640, 3), np.uint8)


def _have_ultralytics():
    try:
        import ultralytics  # noqa: F401
        return True
    except ImportError:
        return False


class TestMissingWeightsRaise(unittest.TestCase):
    """``BackendUnavailable`` for every flavour of "no model here"."""

    def test_no_weights_argument(self):
        with self.assertRaises(detector.BackendUnavailable):
            detector.detect(FRAME, backend='yolo')

    def test_weights_path_that_does_not_exist(self):
        # Depends on which interpreter runs this: with Ultralytics absent the
        # missing-install branch fires first. Both are BackendUnavailable and
        # both name a way out, which is the property that matters.
        with self.assertRaises(detector.BackendUnavailable) as ctx:
            detector.detect(FRAME, backend='yolo',
                            weights='/nonexistent/model.pt')
        message = str(ctx.exception)
        self.assertTrue('not found' in message or 'not installed' in message,
                        message)

    @unittest.skipUnless(_have_ultralytics(), 'ultralytics not installed')
    def test_a_file_that_is_not_a_model(self):
        # Ultralytics raises its own exception type for this; the backend must
        # translate it, or a caller catching BackendUnavailable would crash.
        import tempfile
        with tempfile.NamedTemporaryFile(suffix='.pt', delete=False) as f:
            f.write(b'not a torch checkpoint')
            junk = f.name
        try:
            with self.assertRaises(detector.BackendUnavailable):
                detector.detect(FRAME, backend='yolo', weights=junk)
        finally:
            os.unlink(junk)

    def test_the_empty_list_is_never_returned(self):
        # The whole point: an unusable backend must never look like an empty
        # room to `state.build`.
        try:
            result = detector.detect(FRAME, backend='yolo')
        except detector.BackendUnavailable:
            return
        self.fail('backend=yolo returned %r instead of raising' % (result,))


class TestStateShapeIsBackendIndependent(unittest.TestCase):
    """Same keys, same object keys, whatever produced the detections."""

    def _shape(self, st):
        return (sorted(st),
                sorted(st['objects'][0]) if st['objects'] else None)

    def test_canned_palette_and_yolo_detections_share_a_shape(self):
        palette = [detector.Detection('plate', 0.9, (10, 20, 110, 120),
                                      family='cup|fork|plate',
                                      source='palette')]
        yolo = [detector.Detection('plate', 0.9, (10, 20, 110, 120),
                                   source='yolo')]
        st_p = state.build(FRAME, room='kitchen', detections=palette,
                           expect=['plate'])
        st_y = state.build(FRAME, room='kitchen', detections=yolo,
                           expect=['plate'])
        self.assertEqual(self._shape(st_p), self._shape(st_y))

    def test_source_is_carried_through(self):
        palette = [detector.Detection('cup', 0.8, (1, 2, 30, 40),
                                      family='cup|fork|plate',
                                      source='palette')]
        yolo = [detector.Detection('cup', 0.8, (1, 2, 30, 40), source='yolo')]
        st_p = state.build(FRAME, detections=palette)
        st_y = state.build(FRAME, detections=yolo)
        self.assertEqual(st_p['objects'][0]['source'], 'palette')
        self.assertEqual(st_p['source'], 'palette')
        self.assertEqual(st_y['objects'][0]['source'], 'yolo')
        self.assertEqual(st_y['source'], 'yolo')

    def test_yolo_family_is_the_single_class(self):
        # A trained class *is* the label - there is no palette ambiguity to
        # carry - so `possible` must be the one name, not a family string.
        yolo = [detector.Detection('fork', 0.7, (5, 5, 25, 25),
                                   source='yolo')]
        st = state.build(FRAME, detections=yolo)
        self.assertEqual(st['objects'][0]['possible'], ['fork'])
        self.assertEqual(st['labels'], ['fork'])

    def test_palette_family_is_carried_as_possible(self):
        palette = [detector.Detection('plate', 0.6, (5, 5, 25, 25),
                                      family='cup|fork|plate',
                                      source='palette')]
        st = state.build(FRAME, detections=palette)
        self.assertEqual(st['objects'][0]['possible'],
                         ['cup', 'fork', 'plate'])

    def test_palette_family_shortfall_is_still_counted(self):
        # `_missing` maps through the palette's family table whichever backend
        # produced the detections, so a grey shortfall is still counted per
        # family - honest about the count, silent about the identity. A
        # trained model does not change this code path; changing it is a
        # separate, behaviour-changing decision.
        greys = [detector.Detection('fork', 0.9, (5, 5, 25, 25),
                                    family='cup|fork|plate', source='yolo'),
                 detector.Detection('plate', 0.9, (30, 5, 50, 25),
                                    family='cup|fork|plate', source='yolo')]
        st = state.build(FRAME, detections=greys, expect=['cup', 'fork',
                                                          'plate'])
        self.assertEqual(len(st['missing']), 1)
        self.assertIn('cup|fork|plate', st['missing'][0])

    def test_json_round_trip_for_both_backends(self):
        import json
        for det in (detector.Detection('apple', 0.5, (1, 1, 9, 9),
                                       source='yolo'),
                    detector.Detection('apple', 0.5, (1, 1, 9, 9),
                                       source='palette')):
            st = state.build(FRAME, room='kitchen', detections=[det],
                             expect=['apple'])
            json.dumps(st)


@unittest.skipUnless(_have_ultralytics(),
                     'ultralytics not installed (sim/setup_all.sh)')
class TestRealWeights(unittest.TestCase):
    """Only runs when a checkpoint is actually present."""

    @unittest.skipUnless(os.path.isfile(STOCK),
                         'stock weights not downloaded (sim/weights/yolo26n.pt)')
    def test_stock_weights_load_and_produce_detections_list(self):
        # Stock COCO weights are *wrong* on this scene, but they load and the
        # backend returns Detection objects - the seam works even when the
        # model is useless, which is what makes the trained case a drop-in.
        import cv2
        path = os.path.join(HERE, '..', 'captures', 'nav_scan_kitchen.png')
        if not os.path.exists(path):
            raise unittest.SkipTest('proof frame missing')
        img = cv2.cvtColor(cv2.imread(path), cv2.COLOR_BGR2RGB)
        dets = detector.detect(img, backend='yolo', weights=STOCK,
                               device='cpu')
        self.assertIsInstance(dets, list)
        for det in dets:
            self.assertEqual(det.source, 'yolo')
            self.assertEqual(len(det.bbox), 4)

    @unittest.skipUnless(os.path.isfile(TRAINED),
                         'no trained weights (train one with train_yolo.py)')
    def test_trained_weights_are_not_coco_classes(self):
        trained = detector.YoloBackend(TRAINED)
        names = set(trained.names.values()) \
            if isinstance(trained.names, dict) else set(trained.names)
        # The model was trained on this scene, so it must speak the scene's
        # class names. A COCO checkpoint here would be a wiring mistake.
        self.assertIn('apple', names)
        self.assertIn('cup', names)
        self.assertNotIn('sports ball', names)


if __name__ == '__main__':
    unittest.main(verbosity=2)
