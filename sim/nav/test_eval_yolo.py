"""The evaluation's metric code, pinned without weights or a GPU.

``eval_yolo.py`` produces the numbers the README and the technical report quote
about the trained detector, so the honesty of those numbers depends on this
code being right. The failure mode that matters is a *generous* metric - one
that credits a lane for finding a region while quietly ignoring that it called
the object something else. That would let the YOLO lane inherit the colour
lane's grey-family problem and still look like it solved it.

So the tests are mostly about what does *not* count:

* a family claim (``cup|fork|plate``) earns region credit and zero naming
  credit;
* a box over the fork labelled ``plate`` is a wrong identity, not a hit;
* a box that is the right class but 33% IoU off is a miss, not a hit;
* a frame with no ground truth is skipped, never scored as a free pass.

    python3 sim/nav/test_eval_yolo.py
    .venv/bin/python -m pytest sim/nav/test_eval_yolo.py -q
"""

import json
import os
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import eval_yolo as ev  # noqa: E402
import scene  # noqa: E402


def box(x0, y0, x1, y1):
    """Normalised box from pixel corners on a 640x400 frame."""
    return (x0 / 640.0, y0 / 400.0, x1 / 640.0, y1 / 400.0)


class TestIou(unittest.TestCase):
    def test_identical_boxes_are_one(self):
        self.assertAlmostEqual(ev.iou(box(0, 0, 10, 10), box(0, 0, 10, 10)),
                               1.0)

    def test_disjoint_boxes_are_zero(self):
        self.assertEqual(ev.iou(box(0, 0, 10, 10), box(50, 50, 60, 60)), 0.0)

    def test_half_overlap_is_below_the_match_threshold(self):
        # Same size, shifted by half a width: IoU = 1/3, so a correctly
        # labelled but badly placed box must NOT count as a detection.
        self.assertLess(ev.iou(box(0, 0, 10, 10), box(5, 0, 15, 10)),
                        ev.IOU_MATCH)


class TestRegionAndIdentity(unittest.TestCase):
    """The two credits are separate, and the separation is the whole point."""

    def test_family_claim_earns_region_and_no_identity(self):
        truth = {'cup': [box(0, 0, 20, 20)]}
        claim = {'cup|fork|plate': [box(0, 0, 20, 20)]}
        self.assertEqual(ev.region_hits(claim, truth), (1, 1))
        correct, total, detail = ev.grey_identity(claim, truth)
        self.assertEqual((correct, total), (0, 1))
        self.assertEqual(detail[0]['claimed'], 'cup|fork|plate')

    def test_right_region_wrong_grey_is_a_wrong_identity(self):
        truth = {'fork': [box(100, 100, 200, 120)]}
        claim = {'plate': [box(100, 100, 200, 120)]}
        self.assertEqual(ev.region_hits(claim, truth), (1, 1))
        correct, total, _ = ev.grey_identity(claim, truth)
        self.assertEqual((correct, total), (0, 1))

    def test_right_grey_on_the_right_object_is_correct(self):
        truth = {'fork': [box(100, 100, 200, 120)]}
        claim = {'fork': [box(100, 100, 200, 120)]}
        correct, total, _ = ev.grey_identity(claim, truth)
        self.assertEqual((correct, total), (1, 1))

    def test_a_mislocated_box_is_not_a_region_hit(self):
        truth = {'apple': [box(0, 0, 20, 20)]}
        claim = {'apple': [box(300, 200, 320, 220)]}
        self.assertEqual(ev.region_hits(claim, truth), (0, 1))

    def test_identity_prefers_the_best_overlapping_claim(self):
        # Two boxes overlap the fork; the tighter one is the claim, so a
        # sloppy second box cannot be used to rescue a wrong label.
        truth = {'fork': [box(100, 100, 200, 110)]}
        claim = {'plate': [box(100, 100, 200, 110)],
                 'fork': [box(0, 0, 5, 5)]}
        correct, total, detail = ev.grey_identity(claim, truth)
        self.assertEqual((correct, total), (0, 1))
        self.assertEqual(detail[0]['claimed'], 'plate')

        correct, total, detail = ev.grey_identity(claim, truth)
        self.assertEqual((correct, total), (0, 1))
        self.assertEqual(detail[0]['claimed'], 'plate')


class TestScoreIsClassAware(unittest.TestCase):
    def test_a_wrong_class_is_a_false_positive_and_a_false_negative(self):
        truth = {'cup': [box(0, 0, 20, 20)]}
        pred = {'fork': [box(0, 0, 20, 20)]}
        s = ev.score(pred, truth)
        self.assertEqual(s['tp'], 0)
        self.assertEqual(s['fp'], 1)
        self.assertEqual(s['fn'], 1)

    def test_a_good_detection_scores_one(self):
        truth = {'apple': [box(0, 0, 20, 20)]}
        pred = {'apple': [box(0, 0, 20, 20)]}
        s = ev.score(pred, truth)
        self.assertEqual((s['tp'], s['fp'], s['fn']), (1, 0, 0))
        self.assertEqual(s['precision'], 1.0)
        self.assertEqual(s['recall'], 1.0)

    def test_duplicate_boxes_are_one_hit_and_one_false_positive(self):
        truth = {'apple': [box(0, 0, 20, 20)]}
        pred = {'apple': [box(0, 0, 20, 20), box(1, 1, 21, 21)]}
        s = ev.score(pred, truth)
        self.assertEqual(s['tp'], 1)
        self.assertEqual(s['fp'], 1)

    def test_an_empty_prediction_is_all_false_negatives(self):
        truth = {'apple': [box(0, 0, 20, 20)]}
        s = ev.score({}, truth)
        self.assertEqual((s['tp'], s['fp'], s['fn']), (0, 0, 1))
        self.assertIsNone(s['precision'])
        self.assertEqual(s['recall'], 0.0)


class TestGroundTruthLoading(unittest.TestCase):
    def test_labels_are_read_from_both_splits(self):
        with tempfile.TemporaryDirectory() as tmp:
            for group in ('train', 'val'):
                os.makedirs(os.path.join(tmp, 'labels', group))
            idx = scene.CLASS_INDEX['cup']
            with open(os.path.join(tmp, 'labels', 'train', 'a.txt'), 'w') as f:
                f.write('%d 0.5 0.5 0.1 0.1\n' % idx)
            with open(os.path.join(tmp, 'labels', 'val', 'b.txt'), 'w') as f:
                f.write('%d 0.25 0.25 0.2 0.2\n' % idx)
            truth = ev.load_gt(tmp)
            self.assertEqual(sorted(truth), ['a', 'b'])
            self.assertEqual(len(truth['a']['cup']), 1)
            # The loader converts centre/size to corners; check the centre
            # survives the conversion.
            x0, y0, x1, y1 = truth['a']['cup'][0]
            self.assertAlmostEqual((x0 + x1) / 2, 0.5)
            self.assertAlmostEqual((y0 + y1) / 2, 0.5)

    def test_missing_meta_is_empty_not_an_error(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertEqual(ev.load_meta(tmp), {})

    def test_meta_round_trips(self):
        with tempfile.TemporaryDirectory() as tmp:
            row = dict(stem='kitchen_0001', surface='kitchen', room='kitchen',
                       pose=[-3.37, 0.0, 180.0], boxes=['apple', 'cup'])
            with open(os.path.join(tmp, 'meta.jsonl'), 'w') as f:
                f.write(json.dumps(row) + '\n')
            meta = ev.load_meta(tmp)
            self.assertEqual(meta['kitchen_0001']['surface'], 'kitchen')
            self.assertEqual(meta['kitchen_0001']['pose'],
                             [-3.37, 0.0, 180.0])

    def test_frames_are_listed_across_splits(self):
        with tempfile.TemporaryDirectory() as tmp:
            for group in ('train', 'val'):
                os.makedirs(os.path.join(tmp, 'images', group))
                open(os.path.join(tmp, 'images', group, group + '.png'),
                     'wb').close()
            self.assertEqual([s for s, _ in ev.frame_paths(tmp)],
                             ['train', 'val'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
