"""Checks the waypoint-free classifier against the committed proof frames.

Run inside the container (needs cv2 + numpy):

    python3 sim/nav/test_classify.py

``classify.py`` is not told which room it is looking at, so the assertions
are about *families*, not exact labels: the scene deliberately contains pairs
this approach cannot separate by colour (cushion/mug, cup/fork/plate). Pinning
the family is the guarantee that actually holds.
"""

import os
import sys
import unittest

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import classify as c  # noqa: E402
import waypoints as wp  # noqa: E402

CAPTURES = os.environ.get('CAPTURES', os.path.join(HERE, '..', 'captures'))

FRAMES = {
    'kitchen': 'nav_scan_kitchen.png',
    'living_couch': 'nav_scan_living_couch.png',
    'living_tv': 'nav_scan_living_tv.png',
    'base': 'nav_scan_base.png',
}

# The TV stand is the same grey as the wall behind it, so no colour classifier
# can pick it out without being told where to look. ``detect.py`` can, because
# a waypoint gives it the expected position. This is the documented blind spot.
COLOUR_BLIND = {'stand'}


def _load(name):
    path = os.path.join(CAPTURES, name)
    bgr = cv2.imread(path)
    if bgr is None:
        raise unittest.SkipTest('missing capture %s' % path)
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


class TestFamilies(unittest.TestCase):
    def test_indistinguishable_labels_share_a_family(self):
        fam = c.families(c.d.PALETTE)
        self.assertEqual(fam['cushion'], fam['mug'])
        self.assertEqual(fam['cup'], fam['plate'])
        self.assertEqual(fam['cup'], fam['fork'])

    def test_distinct_colours_stay_separate(self):
        fam = c.families(c.d.PALETTE)
        for a, b in (('apple', 'blanket'), ('tv', 'remote'), ('dog', 'apple')):
            with self.subTest(a=a, b=b):
                self.assertNotEqual(fam[a], fam[b])

    def test_extra_labels_make_a_new_family(self):
        palette = dict(c.d.PALETTE, lemon=(240, 240, 60))
        fam = c.families(palette)
        self.assertEqual(fam['lemon'], 'lemon')


class TestClassifyFrames(unittest.TestCase):
    def test_finds_every_expected_object(self):
        for key, name in FRAMES.items():
            img = _load(name)
            with self.subTest(waypoint=key):
                found = c.classify(img)
                self.assertTrue(found, 'nothing detected in %s' % name)
                seen = {r['family'] for r in found}
                fam = c.families(c.d.PALETTE)
                missing = [e for e in wp.WAYPOINTS[key]['expect']
                           if e not in COLOUR_BLIND and fam[e] not in seen]
                self.assertEqual(missing, [], 'not found: %s' % missing)

    def test_stand_is_indistinguishable_from_the_wall(self):
        # Not a bug: the stand's grey is the wall's grey. Pinned so the
        # limitation is visible rather than quietly regressing into a pass.
        found = c.classify(_load(FRAMES['living_tv']))
        self.assertNotIn('stand', {r['family'] for r in found})
        d = c.d.PALETTE['stand']
        self.assertGreater(c.d._lab(d).max(), 0)  # palette still knows it

    def test_tv_fills_its_frame_without_being_called_surface(self):
        # The TV touches three frame edges; it must survive the surface filter.
        found = c.classify(_load(FRAMES['living_tv']))
        self.assertIn('tv', {r['family'] for r in found})

    def test_empty_frame_finds_nothing(self):
        # Wall colour alone is background, not a dozen blobs.
        wall = np.zeros((400, 640, 3), np.uint8)
        wall[:, :] = (129, 129, 129)
        self.assertEqual(c.classify(wall), [])

    def test_draw_marks_the_box(self):
        img = _load(FRAMES['base'])
        found = c.classify(img)
        out = c.draw(img, found, expect=wp.WAYPOINTS['base']['expect'])
        self.assertEqual(out.shape, (img.shape[0], img.shape[1], 3))
        self.assertFalse(np.array_equal(out, cv2.cvtColor(
            img, cv2.COLOR_RGB2BGR)))


class TestCli(unittest.TestCase):
    def test_expect_reports_misses(self):
        img = _load(FRAMES['base'])
        text = c.summarise(c.classify(img), expect=['toolbox', 'mug', 'tv'])
        self.assertIn('expected 3, found 2', text)
        self.assertIn('missing: tv', text)

    def test_merge_labels_validates_shape(self):
        import tempfile
        with tempfile.NamedTemporaryFile('w', suffix='.json',
                                         delete=False) as f:
            f.write('{"lemon": [1, 2]}')
            path = f.name
        try:
            with self.assertRaises(ValueError):
                c.merge_labels(c.d.PALETTE, path)
        finally:
            os.unlink(path)


if __name__ == '__main__':
    unittest.main(verbosity=2)
