"""PTY harness for room_nav interactive-mode live checks (test-only).

Spawns `python3 room_nav.py` on a real pseudo-terminal (stdin IS a TTY),
waits for the menu, sends each scripted line, and prints the transcript.
Usage: python3 tty_harness.py <captures_dir> <line> [<line> ...]
Each line is written to the pty; use $EOF for Ctrl-D (VEOF) and $INT for
Ctrl-C. Exits with the child's status (0 expected when 'q'/EOF quits it).
"""
import os
import pty
import select
import signal
import sys
import time

captures, lines = sys.argv[1], sys.argv[2:]
env = dict(os.environ, CAPTURE_DIR=captures)
pid, fd = pty.fork()
if pid == 0:
    os.execve(sys.executable,
              [sys.executable, '-u', 'room_nav.py'], env)

buf = b''


def drain(secs):
    global buf
    end = time.time() + secs
    while time.time() < end:
        r, _, _ = select.select([fd], [], [], 0.2)
        if fd in r:
            try:
                data = os.read(fd, 65536)
            except OSError:
                return False
            if not data:
                return False
            buf += data
            end = time.time() + secs  # keep reading until quiet
        elif buf:
            break
    return True


drain(15)
status = 0
for line in lines:
    if line == '$EOF':
        os.write(fd, b'\x04')
    elif line == '$INT':
        os.write(fd, b'\x03')
    else:
        os.write(fd, (line + '\n').encode())
    drain(30)
    done, status = os.waitpid(pid, os.WNOHANG)
    if done:
        break
    status = 0
else:
    # Lines are still queued behind a running dispatch (a scan takes ~15 s);
    # wait for the child to act on them and exit itself. SIGTERM here would
    # shut rclpy down mid-scan and is NOT a fair test of the q/EOF paths.
    end = time.time() + 90
    while time.time() < end:
        done, status = os.waitpid(pid, os.WNOHANG)
        if done:
            break
        drain(2)
    else:
        os.kill(pid, signal.SIGTERM)
        _, status = os.waitpid(pid, 0)

drain(2)
sys.stdout.write(buf.decode(errors='replace'))
print('\nHARNESS-EXIT=%d' % os.waitstatus_to_exitcode(status))
