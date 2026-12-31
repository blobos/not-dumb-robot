"""stdin / topic-only mode tests for room_nav (no robot, no ROS spin needed).

Covers the bug where launching room_nav with stdin closed immediately
printed "bye": _stdin_loop used to enqueue 'q' on any EOF. These tests pin:

  * EOF on a non-TTY stdin does NOT enqueue quit (backgrounding case);
  * EOF on a TTY stdin still enqueues quit (interactive Ctrl-D);
  * KeyboardInterrupt always quits;
  * --topic-only / one-shot token parsing, incl. mutual exclusion.

Run inside the container (rclpy only exists there):
    docker cp this file + room_nav.py into the container's nav/ dir, then
    source /opt/ros/humble/setup.bash && source /root/ros2_ws/install/setup.bash
    python3 -m pytest test_room_nav_stdin.py -v
"""

import builtins
import io
import queue
import sys
import unittest

HERE = __file__.rsplit('/', 1)[0] if '/' in __file__ else '.'
sys.path.insert(0, HERE)

import lidar  # noqa: E402
import room_nav  # noqa: E402


class _FakeNode:
    """Stand-in for RoomNav: just the queue _stdin_loop touches."""

    def __init__(self):
        self._queue = queue.Queue()


class _FakeStream:
    def __init__(self, tty):
        self._tty = tty

    def isatty(self):
        return self._tty


class TestStdinIsTty(unittest.TestCase):
    def test_tty_detection(self):
        self.assertTrue(room_nav._stdin_is_tty(_FakeStream(True)))
        self.assertFalse(room_nav._stdin_is_tty(_FakeStream(False)))
        # Closed/no-isatty streams are treated as non-TTY, never raise.
        self.assertFalse(room_nav._stdin_is_tty(io.StringIO('')))
        self.assertFalse(room_nav._stdin_is_tty(object()))


class TestStdinLoopEof(unittest.TestCase):
    """_stdin_loop must not turn a non-TTY EOF into a quit."""

    def setUp(self):
        self._real_ok = room_nav.rclpy.ok
        self._real_input = builtins.input
        self._real_stdin = sys.stdin
        room_nav.rclpy.ok = lambda: True

    def tearDown(self):
        room_nav.rclpy.ok = self._real_ok
        builtins.input = self._real_input
        sys.stdin = self._real_stdin

    def _run(self, inputs, tty):
        """Run _stdin_loop with scripted input() and stdin tty-ness.

        `inputs` is a list of lines, or the string 'EOF'/'KI' raised when
        exhausted. Returns the drained queue contents.
        """
        sys.stdin = _FakeStream(tty)
        it = iter(inputs)

        def fake_input(prompt=''):
            item = next(it)
            if item == 'EOF':
                raise EOFError
            if item == 'KI':
                raise KeyboardInterrupt
            return item

        builtins.input = fake_input
        node = _FakeNode()
        room_nav._stdin_loop(node)  # must return, not hang, on EOF paths
        out = []
        while True:
            try:
                out.append(node._queue.get_nowait())
            except queue.Empty:
                return out

    def test_non_tty_eof_does_not_quit(self):
        # The backgrounding bug: stdin from /dev/null / a closed pipe.
        self.assertEqual(self._run(['EOF'], tty=False), [])

    def test_non_tty_lines_then_eof_no_quit(self):
        self.assertEqual(self._run(['2', 'EOF'], tty=False), ['2'])

    def test_tty_eof_quits(self):
        self.assertEqual(self._run(['EOF'], tty=True), ['q'])

    def test_tty_lines_then_eof_quits(self):
        self.assertEqual(self._run(['s', 'EOF'], tty=True), ['s', 'q'])

    def test_keyboard_interrupt_quits_even_non_tty(self):
        self.assertEqual(self._run(['KI'], tty=False), ['q'])


class TestParseArgs(unittest.TestCase):
    def test_no_args_is_interactive(self):
        self.assertEqual(room_nav._parse_args([]), (None, False, None))

    def test_one_shot_token_preserved(self):
        for tok in ('1', '2', '3', 's', 'f', 'q', 'base', 'kitchen', 'living'):
            self.assertEqual(room_nav._parse_args([tok]), (tok, False, None))

    def test_topic_only(self):
        self.assertEqual(room_nav._parse_args(['--topic-only']),
                         (None, True, None))

    def test_topic_only_rejects_token(self):
        token, _to, err = room_nav._parse_args(['--topic-only', '2'])
        self.assertIsNone(token)
        self.assertIn('--topic-only', err)
        token, _to, err = room_nav._parse_args(['2', '--topic-only'])
        self.assertIsNone(token)
        self.assertIn('cannot be combined', err)

    def test_help_and_unknown_flag_are_usage_errors(self):
        for argv in (['--help'], ['-h'], ['--bogus'], ['2', '3'],
                     ['--topic-only', '--topic-only']):
            token, _to, err = room_nav._parse_args(argv)
            self.assertIsNone(token, argv)
            self.assertIn('usage:', err, argv)
            self.assertEqual(room_nav.main(argv), 2, argv)


class _Scan(object):
    """Duck-typed LaserScan for the guard tests below."""


class mock_spin(object):
    """Context manager replacing rclpy.spin_once so drive_to runs offline.

    drive_to's loop is a spin and a publish; with spin_once neutered it runs
    the real control code against the fake scan and publishes into _FakePub.
    """

    def __init__(self, node):
        self.node = node

    def __enter__(self):
        self._real = room_nav.rclpy.spin_once
        room_nav.rclpy.spin_once = lambda *a, **k: None
        return self

    def __exit__(self, *exc):
        room_nav.rclpy.spin_once = self._real
        return False


class _FakePub(object):
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)


class _FakeLogger(object):
    def __init__(self):
        self.warns = []

    def warn(self, msg):
        self.warns.append(msg)


class _FakeClock(object):
    """A stand-in RoomNav with just what drive_to/turn_to touch.

    No rclpy node, no ROS graph: the guard decision is plain Python, so the
    drive path can be driven (and refused) with a fake scan.
    """

    def __init__(self, pose, scan, now):
        self.pose = pose
        self.laser = scan
        self.scan_stamp = now
        self._sim_now = now
        self.scan_topic = lidar.scan_topic()
        self.cmd = _FakePub()
        self.guard_refusals = []
        self._logger = _FakeLogger()

    def get_logger(self):
        return self._logger

    def spin(self, seconds):
        pass

    scan_age = room_nav.RoomNav.scan_age
    _guard = room_nav.RoomNav._guard
    _stop = room_nav.RoomNav._stop


def _fake_scan(angle_deg, value, n=270, amin=-1.46263, amax=1.46263):
    """A scan whose ray nearest *angle_deg* reads *value*; rest are +inf."""
    import math as _m
    inc = (amax - amin) / (n - 1)
    s = _Scan()
    s.angle_min, s.angle_max, s.angle_increment = amin, amax, inc
    s.range_min, s.range_max = 0.08, 10.0
    s.ranges = [float('inf')] * n
    i = int(round((_m.radians(angle_deg) - amin) / inc))
    s.ranges[i] = value
    return s


class TestDriveToGuard(unittest.TestCase):
    """The drive path refuses on the lidar, and says so."""

    def _drive(self, node, tx, ty, **kw):
        with mock_spin(node):
            return room_nav.RoomNav.drive_to(node, tx, ty, timeout=5.0, **kw)

    def test_a_blocked_sector_stops_the_drive(self):
        node = _FakeClock(pose=(0.0, 0.0, 0.0),
                          scan=_fake_scan(0.0, 0.14), now=100.0)
        self._drive(node, 1.0, 0.0)
        self.assertEqual(node.guard_refusals[0]['status'], 'blocked')
        self.assertIn('0.14 m', node.guard_refusals[0]['reason'])
        # The refusal is printed too: execute.run parses room_nav stdout.
        self.assertTrue(any('0.14 m' in w for w in node._logger.warns))
        # Nothing was commanded into the obstacle.
        self.assertTrue(all(getattr(t, 'linear', None) is None or
                            (t.linear.x == 0 and t.linear.y == 0)
                            for t in node.cmd.sent))

    def test_a_clear_sector_drives_and_stops_at_the_goal(self):
        node = _FakeClock(pose=(0.0, 0.0, 0.0),
                          scan=_fake_scan(0.0, 5.0), now=100.0)
        node2 = _FakeClock(pose=(0.0, 0.0, 0.0),
                           scan=_fake_scan(0.0, 5.0), now=100.0)
        # With a clear scan the loop publishes a non-zero command.
        with mock_spin(node2):
            room_nav.RoomNav.drive_to(node2, 1.0, 0.0, timeout=0.2)
        self.assertEqual(node2.guard_refusals, [])
        self.assertTrue(any(getattr(t.linear, 'x', 0) > 0
                            for t in node2.cmd.sent))

    def test_a_missing_scan_is_reported_not_driven_blind(self):
        node = _FakeClock(pose=(0.0, 0.0, 0.0), scan=None, now=100.0)
        self._drive(node, 1.0, 0.0)
        self.assertEqual(node.guard_refusals[0]['status'], 'absent')
        self.assertIn('refusing to drive blind',
                      node.guard_refusals[0]['reason'])

    def test_a_stale_scan_is_reported_not_driven_blind(self):
        node = _FakeClock(pose=(0.0, 0.0, 0.0),
                          scan=_fake_scan(0.0, 5.0), now=100.0)
        node._sim_now = 200.0          # 100 s old in the sim clock
        self._drive(node, 1.0, 0.0)
        self.assertEqual(node.guard_refusals[0]['status'], 'stale')
        self.assertIn('100.0 s old', node.guard_refusals[0]['reason'])

    def test_guard_can_be_turned_off_for_a_caller_that_needs_it(self):
        node = _FakeClock(pose=(0.0, 0.0, 0.0), scan=None, now=100.0)
        with mock_spin(node):
            room_nav.RoomNav.drive_to(node, 1.0, 0.0, timeout=0.2, guard=False)
        self.assertEqual(node.guard_refusals, [])


class TestScanAge(unittest.TestCase):
    def test_age_is_sim_time_from_the_odom_reference(self):
        node = _FakeClock(pose=(0, 0, 0), scan=None, now=10.0)
        node._sim_now, node.scan_stamp = 12.5, 11.0
        self.assertAlmostEqual(room_nav.RoomNav.scan_age(node), 1.5)

    def test_no_stamps_is_no_age_not_a_fresh_scan(self):
        node = _FakeClock(pose=(0, 0, 0), scan=None, now=None)
        self.assertIsNone(room_nav.RoomNav.scan_age(node))


if __name__ == '__main__':
    unittest.main(verbosity=2)
