"""Checks that the room waypoints really frame their targets in one shot.

Run without ROS:  python3 sim/nav/test_geometry.py
"""

import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import geometry as g  # noqa: E402
import waypoints as wp  # noqa: E402


class TestCameraModel(unittest.TestCase):
    def test_intrinsics_match_sdf(self):
        # fx = (w/2) / tan(hfov/2); square pixels mean fy == fx.
        expected = (g.IMAGE_W / 2.0) / math.tan(g.HFOV / 2.0)
        self.assertAlmostEqual(g.FX, expected, places=6)
        self.assertEqual(g.FY, g.FX)

    def test_optical_axis_is_image_centre(self):
        # project() takes the CAMERA position, not the robot position.
        rxy = (0.0, 0.0)
        yaw = 0.0
        cam = g.camera_xy(rxy, yaw)
        f, _, _ = g._basis(yaw, g.CAM_PITCH_DOWN)
        for dist in (0.5, 1.0, 2.0):
            point = (cam[0] + f[0] * dist, cam[1] + f[1] * dist,
                     g.CAM_HEIGHT + f[2] * dist)
            u, v, _ = g.project(point, cam, yaw)
            self.assertAlmostEqual(u, g.IMAGE_W / 2.0, places=6)
            self.assertAlmostEqual(v, g.IMAGE_H / 2.0, places=6)

    def test_square_pixels(self):
        # vfov follows from the aspect ratio, not from the hfov alone.
        self.assertAlmostEqual(
            math.degrees(2.0 * math.atan(g.VCOV)), 39.7, places=1)

    def test_top_edge_looks_above_horizon(self):
        # tan(vfov/2) > tan(pitch) with square pixels at 640x400, so the top
        # of the frame tilts up: that is why walls/rooms fit in one frame.
        self.assertGreater(math.atan(g.VCOV), g.CAM_PITCH_DOWN)

    def test_point_behind_camera_is_culled(self):
        # Camera at x=1 facing +X: a point at the origin is behind it.
        self.assertIsNone(g.project((0.0, 0.0, 0.1), (1.0, 0.0), 0.0))
        self.assertIsNotNone(g.project((3.0, 0.0, 0.1), (1.0, 0.0), 0.0))

    def test_farther_objects_appear_higher(self):
        # Ground truth for a downward-pitched camera; catches a flipped axis.
        cam = g.camera_xy((0.0, 0.0), 0.0)
        near = g.project((cam[0] + 0.8, 0.0, 0.28), cam, 0.0)[1]
        far = g.project((cam[0] + 2.0, 0.0, 0.28), cam, 0.0)[1]
        self.assertLess(far, near)

    def test_floor_visible_within_range(self):
        cam = g.camera_xy((0.0, 0.0), 0.0)
        p = g.project((cam[0] + 1.2, 0.0, 0.0), cam, 0.0)
        self.assertIsNotNone(p)
        self.assertGreaterEqual(p[1], 0.0)
        self.assertLessEqual(p[1], g.IMAGE_H)


class TestWaypoints(unittest.TestCase):
    MARGIN = 10  # px

    def test_every_target_is_in_frame(self):
        for name, w in wp.WAYPOINTS.items():
            rxy = (w['x'], w['y'])
            for t in w['targets']:
                with self.subTest(waypoint=name, target=t):
                    p = g.project(t, g.camera_xy(rxy, w['yaw']), w['yaw'])
                    self.assertIsNotNone(p, 'target behind camera')
                    u, v, depth = p
                    self.assertGreater(depth, 0.0)
                    self.assertGreaterEqual(u, self.MARGIN)
                    self.assertLessEqual(u, g.IMAGE_W - self.MARGIN)
                    self.assertGreaterEqual(v, self.MARGIN)
                    self.assertLessEqual(v, g.IMAGE_H - self.MARGIN)

    def test_objects_are_large_enough_to_detect(self):
        # A 10 cm object should cover a usable number of pixels.
        for name, w in wp.WAYPOINTS.items():
            rxy = (w['x'], w['y'])
            for t in w['targets']:
                with self.subTest(waypoint=name, target=t):
                    self.assertGreater(
                        g.pixel_size(0.10, t, rxy, w['yaw']), 20.0)

    def test_waypoints_are_inside_the_walls(self):
        for name, w in wp.WAYPOINTS.items():
            with self.subTest(waypoint=name):
                self.assertGreater(w['x'], -6.0)
                self.assertLess(w['x'], 6.0)
                self.assertGreater(w['y'], -2.0)
                self.assertLess(w['y'], 2.0)

    def test_stops_resolve(self):
        self.assertEqual(wp.stop_names(), ['base', 'kitchen', 'living'])
        for name, keys in wp.STOPS.items():
            self.assertTrue(keys, '%s has no waypoints' % name)
            for key in keys:
                self.assertIn(key, wp.WAYPOINTS)
                self.assertEqual(wp.WAYPOINTS[key]['room'],
                                 'living' if name == 'living' else name)

    def test_living_room_scans_both_surfaces(self):
        # Couch items and the TV face opposite ways - one pose cannot see both.
        self.assertEqual(len(wp.routes('living')), 2)


if __name__ == '__main__':
    unittest.main(verbosity=2)
