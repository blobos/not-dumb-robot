"""Checks the frame verifier against the committed proof frames.

Run inside the container (needs cv2 + numpy):

    python3 sim/nav/test_detect.py

Point ``CAPTURES`` at ``sim/captures`` (default is relative to this file) so
the test does not need the simulator running.
"""

import os
import sys
import unittest

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import detect as d  # noqa: E402
import waypoints as wp  # noqa: E402

CAPTURES = os.environ.get(
    'CAPTURES', os.path.join(HERE, '..', 'captures'))

# waypoint -> (proof-frame name, robot pose at capture). The poses are the ones
# the waypoint stops at, recorded when the frames were taken; detection is
# pose-dependent, which is the whole point.
FRAMES = {
    'kitchen': ('nav_scan_kitchen.png', (-3.37, 0.0, np.pi)),
    'living_couch': ('nav_scan_living_couch.png', (4.52, -0.12, -np.pi / 2)),
    'living_tv': ('nav_scan_living_tv.png', (4.50, 0.55, np.pi / 2)),
    'base': ('nav_scan_base.png', (0.61, 0.83, np.pi / 2)),
}


def _load(name):
    path = os.path.join(CAPTURES, name)
    bgr = cv2.imread(path)
    if bgr is None:
        raise unittest.SkipTest('missing capture %s' % path)
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


class TestVerifyFrame(unittest.TestCase):
    def test_every_expected_object_is_found(self):
        for key, (name, pose) in FRAMES.items():
            img = _load(name)
            with self.subTest(waypoint=key):
                results = d.verify_frame(img, key, pose)
                names = [r['name'] for r in results]
                self.assertEqual(names, wp.WAYPOINTS[key]['expect'])
                missed = [r['name'] for r in results if not r['found']]
                self.assertEqual(missed, [], 'not found: %s' % missed)

    def test_wrong_frame_finds_nothing(self):
        # A kitchen frame reported against the base waypoint must not pass.
        img = _load(FRAMES['kitchen'][0])
        results = d.verify_frame(img, 'base', FRAMES['kitchen'][1])
        self.assertFalse(any(r['found'] for r in results))

    def test_pose_matters(self):
        # Verify from a pose 0.5 m to the side; the search window (36 px) must
        # not be wide enough to paper over that error. A sideways shift is the
        # one that moves projections horizontally - an x-offset only rescales.
        img = _load(FRAMES['kitchen'][0])
        x, y, yaw = FRAMES['kitchen'][1]
        results = d.verify_frame(img, 'kitchen', (x, y + 0.5, yaw))
        self.assertLess(sum(1 for r in results if r['found']), len(results))


class TestPalette(unittest.TestCase):
    def test_every_expected_label_has_a_colour(self):
        for key, w in wp.WAYPOINTS.items():
            for name in w['expect']:
                with self.subTest(waypoint=key, label=name):
                    self.assertIn(name, d.PALETTE)

    def test_targets_and_expect_run_in_lockstep(self):
        for key, w in wp.WAYPOINTS.items():
            with self.subTest(waypoint=key):
                self.assertEqual(len(w['targets']), len(w['expect']))


if __name__ == '__main__':
    unittest.main(verbosity=2)