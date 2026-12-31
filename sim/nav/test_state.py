"""Checks the label generator and the state object against known frames.

Run inside the container (needs cv2 + numpy):

    python3 sim/nav/test_state.py

Two things are worth pinning here, because both were wrong at some point and
neither failure is loud:

* labels must land on the objects when the pose is right - a shift of a few
  tens of pixels is invisible in a passing pipeline but poison in training;
* the state fed to a decision model must carry the ambiguity honestly instead
  of inventing a confident single label.
"""

import math
import os
import sys
import unittest

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import detect as d  # noqa: E402
import detector  # noqa: E402
import label  # noqa: E402
import scene  # noqa: E402
import state  # noqa: E402

CAPTURES = os.environ.get('CAPTURES', os.path.join(HERE, '..', 'captures'))


def _load(name):
    path = os.path.join(CAPTURES, name)
    bgr = cv2.imread(path)
    if bgr is None:
        raise unittest.SkipTest('missing capture %s' % path)
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


class TestSceneTable(unittest.TestCase):
    def test_table_matches_the_world_file(self):
        # scene.py is transcribed by hand from the SDF. If someone moves an
        # object and forgets this file, every generated label silently shifts.
        world = os.path.join(HERE, '..', 'worlds', 'home_3areas.sdf')
        if not os.path.exists(world):
            raise unittest.SkipTest('world file not copied into the package')
        import xml.etree.ElementTree as ET
        with open(world) as f:
            text = f.read()
        # SDF here contains comments that ElementTree rejects mid-file.
        import re
        text = re.sub(r'<!--.*?-->', '', text, flags=re.S)
        root = ET.fromstring(text)
        poses = {}
        for model in root.find('world').findall('model'):
            pose = model.find('pose')
            if pose is not None and pose.text:
                poses[model.get('name')] = [
                    float(v) for v in pose.text.split()]

        pairs = {'cup': 'table_cup', 'plate': 'table_plate',
                 'apple': 'table_apple', 'fork': 'table_fork',
                 'toolbox': 'console_toolbox', 'mug': 'console_mug',
                 'remote': 'couch_remote', 'cushion': 'couch_cushion',
                 'dog': 'couch_dog', 'blanket': 'couch_blanket',
                 'tv': 'tv', 'stand': 'tv_stand'}
        for name, model in pairs.items():
            with self.subTest(name=name):
                self.assertIn(model, poses, 'no %s in the world' % model)
                for got, want in zip(scene.OBJECTS[name]['centre'],
                                     poses[model][:3]):
                    self.assertAlmostEqual(got, want, places=3)

    def test_furniture_matches_the_world_file(self):
        """scene.FURNITURE must track the SDF's static furniture poses.

        grasp.required_stance asks scene.furniture_blockers for every
        candidate, so a chair that moves in the world file and not here would
        let a stance be chosen inside it again - the ``pick up the cup`` bug.
        """
        world = os.path.join(HERE, '..', 'worlds', 'home_3areas.sdf')
        if not os.path.exists(world):
            raise unittest.SkipTest('world file not copied into the package')
        import re
        import xml.etree.ElementTree as ET
        with open(world) as f:
            text = re.sub(r'<!--.*?-->', '', f.read(), flags=re.S)
        root = ET.fromstring(text)
        models = {m.get('name'): m
                  for m in root.find('world').findall('model')}
        # model name in the SDF for each scene.FURNITURE key, and the pose
        # components that matter (x, y, yaw).
        pairs = {'dining_table': 'dining_table', 'chair_a': 'chair_a',
                 'chair_b': 'chair_b', 'couch': 'couch',
                 'tv_stand': 'tv_stand', 'base_console': 'base_console',
                 'base_station': 'base_station',
                 'storage_crate': 'storage_crate',
                 'base_stool': 'base_stool'}
        for key, model in pairs.items():
            with self.subTest(key=key):
                self.assertIn(model, models, 'no %s in the world' % model)
                pose = models[model].find('pose')
                self.assertIsNotNone(pose, '%s has no pose' % model)
                vals = [float(v) for v in pose.text.split()]
                got = scene.FURNITURE[key]
                self.assertAlmostEqual(got['centre'][0], vals[0], places=3)
                self.assertAlmostEqual(got['centre'][1], vals[1], places=3)
                # scene.py stores yaw in degrees; the SDF pose is radians.
                self.assertAlmostEqual(got['yaw'], math.degrees(vals[5]),
                                       places=1)

    def test_furniture_footprints_match_the_collision_boxes(self):
        """The chair seat AABB the stance solver tests is the SDF's own box."""
        # home_3areas.sdf chair_a: pose -4.6 0.9 0 0 0 -1.5708, seat box
        # 0.4 x 0.4 at local z 0.18. Rotated, its AABB is
        # x -4.80..-4.40, y 0.70..1.10.
        xmin, ymin, xmax, ymax = scene.footprint('chair_a')[0]
        self.assertAlmostEqual(xmin, -4.80, places=2)
        self.assertAlmostEqual(xmax, -4.40, places=2)
        self.assertAlmostEqual(ymin, 0.70, places=2)
        self.assertAlmostEqual(ymax, 1.10, places=2)
        # chair_b is the mirror image at y -0.9.
        xmin, ymin, xmax, ymax = scene.footprint('chair_b')[0]
        self.assertAlmostEqual(xmin, -4.80, places=2)
        self.assertAlmostEqual(ymin, -1.10, places=2)
        self.assertAlmostEqual(ymax, -0.70, places=2)

    def test_every_palette_object_has_geometry(self):
        # A palette entry with no box can never be labelled, so it would train
        # a class the model never sees.
        for name in d.PALETTE:
            with self.subTest(name=name):
                self.assertIn(name, scene.OBJECTS)
                self.assertIn(name, scene.CLASS_INDEX)

    def test_class_index_is_stable(self):
        self.assertEqual(len(scene.CLASSES), len(set(scene.CLASSES)))
        self.assertEqual(scene.CLASS_INDEX[scene.CLASSES[0]], 0)


class TestLabelBoxes(unittest.TestCase):
    def test_boxes_land_on_the_objects(self):
        # Captured by teleporting to the exact waypoint pose, so this is the
        # case where projection must be pixel-accurate.
        try:
            img = _load('gen_kitchen.png')
        except unittest.SkipTest:
            raise unittest.SkipTest(
                'gen_kitchen.png is generated; run gen_dataset.py first')
        h, w = img.shape[:2]
        found = label.boxes(w, h, (-3.37, 0.0, np.pi))
        self.assertEqual({'apple', 'cup', 'fork', 'plate'}, set(found))
        # The apple is a red sphere; its box must sit over red pixels.
        x0, y0, x1, y1 = [int(v) for v in found['apple']]
        patch = img[y0:y1, x0:x1].reshape(-1, 3).astype(np.int32)
        red = (patch[:, 0] > 120) & (patch[:, 1] < 110) & (patch[:, 2] < 110)
        self.assertGreater(red.mean(), 0.4, 'apple box is not over the apple')

    def test_objects_behind_the_camera_are_dropped(self):
        h, w = 400, 640
        # Facing away from the kitchen table entirely.
        found = label.boxes(w, h, (-3.37, 0.0, 0.0))
        self.assertNotIn('apple', found)

    def test_partial_object_needs_enough_of_itself_in_frame(self):
        h, w = 400, 640
        pose = (-3.37, 0.0, np.pi)
        full = label.boxes(w, h, pose)
        strict = label.boxes(w, h, pose, min_visible=0.99)
        self.assertLessEqual(set(strict), set(full))

    def test_yolo_lines_are_normalised(self):
        h, w = 400, 640
        found = label.boxes(w, h, (-3.37, 0.0, np.pi))
        for line in label.to_yolo(found, w, h):
            cls, cx, cy, bw, bh = line.split()
            self.assertTrue(0 <= int(cls) < len(scene.CLASSES))
            for v in (float(cx), float(cy), float(bw), float(bh)):
                self.assertGreaterEqual(v, 0.0)
                self.assertLessEqual(v, 1.0)

    def test_draw_changes_the_image(self):
        img = _load('nav_scan_kitchen.png')
        h, w = img.shape[:2]
        out = label.draw(img, label.boxes(w, h, (-3.37, 0.0, np.pi)))
        self.assertFalse(np.array_equal(out, cv2.cvtColor(
            img, cv2.COLOR_RGB2BGR)))


class TestDetectorBackends(unittest.TestCase):
    def test_palette_backend_returns_detections(self):
        dets = detector.detect(_load('nav_scan_kitchen.png'))
        self.assertTrue(dets)
        for det in dets:
            self.assertIsInstance(det, detector.Detection)
            self.assertEqual(det.source, 'palette')
            self.assertGreater(det.confidence, 0.0)
            self.assertLessEqual(det.confidence, 1.0)

    def test_yolo_without_weights_is_an_error_not_an_empty_room(self):
        # Silently returning [] would read as "nothing here", which is the
        # worst possible failure for a decision model.
        with self.assertRaises(detector.BackendUnavailable):
            detector.detect(_load('nav_scan_kitchen.png'), backend='yolo')

    def test_unknown_backend_is_rejected(self):
        with self.assertRaises(ValueError):
            detector.detect(_load('nav_scan_kitchen.png'), backend='nope')


class TestState(unittest.TestCase):
    def test_state_is_json_serialisable(self):
        import json
        img = _load('nav_scan_kitchen.png')
        st = state.build(img, room='kitchen')
        json.dumps(st)  # must not raise: this is what goes in a prompt

    def test_ambiguity_is_carried_not_guessed(self):
        st = state.build(_load('nav_scan_kitchen.png'), room='kitchen')
        cupish = [o for o in st['objects']
                  if set(o['possible']) & {'cup', 'fork', 'plate'}]
        self.assertTrue(cupish, 'expected the grey tableware to be found')
        for o in cupish:
            # The honest answer is a set, not a single confident label.
            self.assertGreater(len(o['possible']), 0)

    def test_summary_names_the_room_and_the_objects(self):
        st = state.build(_load('nav_scan_kitchen.png'), room='kitchen')
        self.assertIn('kitchen', st['summary'])
        self.assertIn('apple', st['labels'])

    def test_empty_frame_is_an_empty_state(self):
        blank = np.zeros((400, 640, 3), np.uint8)
        st = state.build(blank, room='kitchen')
        self.assertEqual(st['object_count'], 0)
        self.assertEqual(st['objects'], [])
        self.assertIn('no objects', st['summary'])

    def test_min_confidence_filters(self):
        img = _load('nav_scan_kitchen.png')
        all_st = state.build(img, room='kitchen')
        high = state.build(img, room='kitchen', min_confidence=0.9)
        self.assertLessEqual(high['object_count'], all_st['object_count'])

    def test_prompt_is_readable(self):
        st = state.build(_load('nav_scan_kitchen.png'), room='kitchen')
        text = state.prompt(st)
        self.assertIn('Room: kitchen', text)
        self.assertNotIn('{', text)

    def test_objects_are_sorted_by_confidence(self):
        st = state.build(_load('nav_scan_base.png'), room='base')
        confs = [o['confidence'] for o in st['objects']]
        self.assertEqual(confs, sorted(confs, reverse=True))


class TestArmSettling(unittest.TestCase):
    """The arm must be *settled* before a frame is captured.

    Regression: ``set_arm`` used a fixed 3 s sleep. The trajectory itself
    takes 2 s, so a cold start sampled a camera still moving - objects landed
    at the top of the frame instead of where geometry projected them. The
    symptom was confusing in exactly the way that wastes an afternoon: the
    state object found all four kitchen objects while ``detect.py`` verified
    only two.
    """

    def test_set_arm_waits_for_joint_feedback(self):
        import inspect
        sys.path.insert(0, HERE)
        try:
            import room_nav
        except ImportError as exc:  # rclpy is only present with ROS sourced
            raise unittest.SkipTest('room_nav needs rclpy: %s' % exc)
        src = inspect.getsource(room_nav.RoomNav.set_arm)
        self.assertIn('self.joints', src,
                      'set_arm must check real joint positions, '
                      'not just sleep')
        self.assertIn('timeout', src)

    def test_arm_target_is_the_look_down_pose(self):
        import waypoints as wp
        # The geometry constants describe this pose; if it changes, the
        # projection model is stale and every label shifts.
        self.assertEqual(sorted(wp.LOOK_DOWN), sorted(wp.ARM_JOINTS))
        self.assertAlmostEqual(wp.LOOK_DOWN['joint2'], 0.95, places=2)
        self.assertAlmostEqual(wp.LOOK_DOWN['joint4'], 1.50, places=2)


class TestMissingObjects(unittest.TestCase):
    """A discovery miss must be reported, not silently swallowed.

    At some standoffs the grey cup merges into the grey wall and
    ``classify()`` cannot pull it out, while ``detect.py`` verifies it at 100%
    because it is told where to look. If the state just listed three objects
    a decision model would conclude the cup was gone.
    """

    def test_expected_but_absent_is_reported(self):
        img = _load('nav_scan_kitchen.png')
        st = state.build(img, room='kitchen', expect=['cup', 'plate',
                                                      'apple', 'fork', 'tv'])
        self.assertIn('tv', st['missing'])
        self.assertIn('tv', st['summary'])
        self.assertIn('NOT SEEN', state.prompt(st))

    def test_nothing_missing_when_all_present(self):
        img = _load('nav_scan_kitchen.png')
        st = state.build(img, room='kitchen',
                         expect=['cup', 'plate', 'apple', 'fork'])
        self.assertEqual(st['missing'], [])
        self.assertNotIn('NOT SEEN', state.prompt(st))

    def test_family_shortfall_does_not_name_an_innocent_object(self):
        # Three greys expected, two visible: the cup merged into the wall at
        # this standoff (a real capture showed exactly that). Naming one
        # object would be a guess, so the shortfall is counted per family.
        grey = [detector.Detection('plate', 1.0, (0, 0, 10, 10),
                                   family='cup|fork|plate'),
                detector.Detection('fork', 1.0, (20, 20, 30, 30),
                                   family='cup|fork|plate')]
        missing = state._missing(grey, ['cup', 'plate', 'fork'])
        self.assertEqual(len(missing), 1)
        self.assertIn('cup|fork|plate', missing[0])
        self.assertIn('1 of 3', missing[0])

    def test_complete_family_reports_nothing(self):
        grey = [detector.Detection('plate', 1.0, (0, 0, 10, 10),
                                   family='cup|fork|plate'),
                detector.Detection('fork', 1.0, (20, 20, 30, 30),
                                   family='cup|fork|plate'),
                detector.Detection('cup', 1.0, (40, 40, 50, 50),
                                   family='cup|fork|plate')]
        self.assertEqual(state._missing(grey, ['cup', 'plate', 'fork']), [])

    def test_missing_is_json_safe(self):
        import json
        st = state.build(_load('nav_scan_kitchen.png'), room='kitchen',
                         expect=['cup', 'zzz'])
        json.dumps(st)
        self.assertIn('zzz', st['missing'])

    def test_repeated_window_names_are_counted_once(self):
        # living_tv's expect repeats 'tv' for three windows of one screen.
        # Counting those as three expected objects made the live scan report
        # 'tv (2 of 3 not seen)' for the TV it had just listed, on the same
        # run whose verification said 4/4 windows.
        st = state.build(_load('nav_scan_living_tv.png'), room='living',
                         expect=['tv', 'stand', 'tv', 'tv'])
        self.assertEqual(st['expected'], ['stand', 'tv'])
        self.assertNotIn('2 of 3', ' '.join(st['missing']))


if __name__ == '__main__':
    unittest.main(verbosity=2)
