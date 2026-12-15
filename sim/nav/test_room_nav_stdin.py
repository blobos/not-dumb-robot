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


if __name__ == '__main__':
    unittest.main(verbosity=2)
