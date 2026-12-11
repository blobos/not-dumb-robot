#!/usr/bin/env python3
"""Room navigation for the 3-area home scene.

Numbered stops, and a one-shot scan at each stop:

    ros2 run robot_gazebo room_nav.py          # interactive menu
    ros2 run robot_gazebo room_nav.py 2        # go straight to kitchen
    # or, from another shell:
    ros2 topic pub --once /room_nav/request std_msgs/msg/String '{data: "3"}'

Stops:
    1  home / base     2  kitchen     3  living room     0  quit

Why a stop is also a scan: the waypoints in ``waypoints.py`` are standoff poses
chosen so the camera takes in the whole target surface in a single frame. So
reaching a stop *is* the scan - there is no need to run CV while driving. The
node captures one frame per stop and reports what it saw.

This is deliberately not Nav2. The scene is three rectangles joined by wide
doorways, so a straight-line controller through a few transit points is enough,
and it has no map/AMCL dependency to get wrong. Swap in Nav2 later if the
layout gets complicated; the waypoints stay the same.
"""

import json
import math
import os
import queue
import sys
import threading
import time

# nav/ is copied in beside this file; import the modules, not the package.
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import detect as detector  # noqa: E402
import flash  # noqa: E402
import state as world_state  # noqa: E402
import waypoints as wp  # noqa: E402

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from PIL import Image as PILImage
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

MENU = """
Commands
  1  return to base
  2  go to kitchen
  3  go to living room
  s  scan here (capture, flash, report)
  f  toggle flash here
  q  quit
"""


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RoomNav(Node):
    def __init__(self, out_dir=None):
        super().__init__('room_nav')
        # Frames land next to the package as captures/, the same directory the
        # committed proof frames live in - so every PNG this node writes is in
        # one obvious place instead of whatever directory the shell was in.
        self.out_dir = os.path.abspath(
            out_dir or os.environ.get('CAPTURE_DIR')
            or os.path.join(HERE, '..', 'captures'))
        os.makedirs(self.out_dir, exist_ok=True)
        self.cmd = self.create_publisher(Twist, '/controller/cmd_vel', 10)
        self.arm = self.create_publisher(
            JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.joints = None
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(
            JointState, '/joint_states', self._on_joints, 10)
        self.create_subscription(Image, '/depth_cam/depth_cam',
                                 self._on_image, 10)
        self.request_sub = self.create_subscription(
            String, '/room_nav/request', self._on_request, 10)
        self.pose = None
        self.img = None
        self.flash_on = False
        self._queue = queue.Queue()

    # ---------------------------------------------------------------- inputs
    def _on_odom(self, msg):
        p = msg.pose.pose.position
        self.pose = (p.x, p.y, yaw_of(msg.pose.pose.orientation))

    def _on_joints(self, msg):
        by_name = dict(zip(msg.name, msg.position))
        if all(n in by_name for n in wp.ARM_JOINTS):
            self.joints = [float(by_name[n]) for n in wp.ARM_JOINTS]

    def _on_image(self, msg):
        self.img = np.frombuffer(bytes(msg.data), np.uint8).reshape(
            msg.height, msg.width, 3)

    def _on_request(self, msg):
        self._queue.put(msg.data.strip())

    def spin(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.03)

    def wait_ready(self, timeout=30.0):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.pose is not None and self.img is not None:
                return True
        return False

    # ------------------------------------------------------------------- arm
    def set_arm(self, pose, settle=1.0, timeout=15.0, tol=0.06):
        """Move the arm and *wait until it is actually there*.

        A fixed sleep is not enough and the failure is nasty: the trajectory
        takes ~2 s to execute, so sampling after 3 s from a cold start catches
        a camera still moving. The frames then look plausible - objects
        visible, just higher in frame than the geometry predicts - and the
        only symptom is that verification misses what state.py finds.
        """
        traj = JointTrajectory()
        traj.joint_names = list(wp.ARM_JOINTS)
        point = JointTrajectoryPoint()
        point.positions = [float(pose[n]) for n in wp.ARM_JOINTS]
        point.time_from_start.sec = 2
        traj.points = [point]
        # The controller needs a few publishes before it picks the goal up.
        for _ in range(8):
            self.arm.publish(traj)
            self.spin(0.1)

        want = [float(pose[n]) for n in wp.ARM_JOINTS]
        end = time.time() + timeout
        while time.time() < end and rclpy.ok():
            self.spin(0.1)
            now = self.joints
            if now is None:
                continue
            err = max(abs(now[i] - want[i]) for i in range(len(want)))
            if err <= tol:
                break
        else:
            self.get_logger().warn('arm did not reach %s within %.0fs - the '
                                   'frame may be captured mid-move'
                                   % (want, timeout))
        self.spin(settle)

    # -------------------------------------------------------------- driving
    def _stop(self):
        for _ in range(20):
            self.cmd.publish(Twist())
            self.spin(0.04)

    def turn_to(self, yaw, tol=0.05, timeout=20.0):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.pose is None:
                continue
            err = math.atan2(math.sin(yaw - self.pose[2]),
                             math.cos(yaw - self.pose[2]))
            if abs(err) < tol:
                break
            tw = Twist()
            tw.angular.z = max(-1.0, min(1.0, 1.5 * err))
            self.cmd.publish(tw)
        self._stop()

    def drive_to(self, tx, ty, tol=0.06, timeout=90.0):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.pose is None:
                continue
            x, y, yaw = self.pose
            ex, ey = tx - x, ty - y
            dist = math.hypot(ex, ey)
            if dist <= tol:
                break
            # Mecanum base: translate holonomically, keep heading steady.
            c, s = math.cos(-yaw), math.sin(-yaw)
            vx, vy = 0.30 * ex / dist, 0.30 * ey / dist
            tw = Twist()
            tw.linear.x = c * vx - s * vy
            tw.linear.y = s * vx + c * vy
            self.cmd.publish(tw)
        self._stop()
        return self.pose

    def goto(self, key):
        """Drive to a waypoint, facing the way it should end up."""
        w = wp.WAYPOINTS[key]
        room = w['room']
        # Turn before moving so the arm/camera lead the way through doorways.
        self.turn_to(w['yaw'])
        for tx, ty in wp.TRANSIT.get(room, []):
            self.drive_to(tx, ty)
        self.drive_to(w['x'], w['y'])
        self.turn_to(w['yaw'], tol=0.03, timeout=15.0)
        return self.pose

    # ------------------------------------------------------------------ scan
    def _flash(self, on):
        """Scene light. Accepted by Gazebo but does not reach pixels here."""
        if self.pose is None or not flash.flash_effective():
            return
        fn = flash.flash_on if on else flash.flash_off
        ok, detail = fn(self.pose)
        if not ok:
            self.get_logger().warn('flash %s failed: %s'
                                   % ('on' if on else 'off', detail))

    def scan(self, label, waypoint=None):
        """One frame at the stop - the waypoint guarantees the surface fits.

        Lane the flash (a no-op on this stack, see ``flash.py``) and the
        verification in one place so a capture is always reported the same way.
        """
        self.set_arm(wp.LOOK_DOWN)
        self.spin(1.0)
        was_on = self.flash_on
        self._flash(True)
        if not was_on:
            self.spin(0.4)  # let the light reach the sensor before sampling
        try:
            if self.img is None:
                print('  no frame available')
                return None
            path = os.path.join(self.out_dir, 'scan_%s.png' % label)
            PILImage.fromarray(self.img).save(path)
            print('  captured %s' % path)
            if waypoint and waypoint in wp.WAYPOINTS:
                results = detector.verify_frame(self.img, waypoint, self.pose)
                print(detector.summarise(results))
            # The world state a decision model consumes, written beside the
            # frame so an external planner can read it without re-running CV.
            known = waypoint in wp.WAYPOINTS
            room = wp.WAYPOINTS[waypoint]['room'] if known else None
            # Pass the waypoint's expectation through so a discovery miss is
            # reported as "expected but not seen" rather than as absence.
            expect = wp.WAYPOINTS[waypoint]['expect'] if known else None
            self.publish_state(
                label, world_state.build(self.img, room=room, expect=expect))
            return path
        finally:
            if not was_on:
                self._flash(False)

    def publish_state(self, label, st):
        """Print the state and write it beside the frame as JSON.

        The proposal's pipeline is CV -> updated state -> Laya/Qwen, and the
        state is overwritten each inspection. Writing one JSON file per scan
        (same stem as the PNG) keeps that contract without this node having to
        know anything about the decision model.
        """
        print(world_state.prompt(st))
        path = os.path.join(self.out_dir, 'state_%s.json' % label)
        try:
            with open(path, 'w') as f:
                json.dump(st, f, indent=2)
            print('  state -> %s' % path)
        except OSError as exc:
            print('  could not write %s: %s' % (path, exc))

    # -------------------------------------------------------------- commands
    def do_stop(self, name):
        keys = wp.routes(name)
        if self.pose:
            print('  driving to %s (%d view%s) from (%.2f, %.2f)...'
                  % (name, len(keys), '' if len(keys) == 1 else 's',
                     self.pose[0], self.pose[1]))
        self.set_arm(wp.ARM_TUCK)
        for key in keys:
            self.goto(key)
            if self.pose:
                print('  at %-12s (%.2f, %.2f) facing %.0f deg - whole '
                      'surface in one frame'
                      % (key, self.pose[0], self.pose[1],
                         math.degrees(self.pose[2])))
            self.scan(key, waypoint=key)
        if self.pose:
            print('  done: %d one-frame capture%s in %s'
                  % (len(keys), '' if len(keys) == 1 else 's', name))

    def dispatch(self, raw):
        cmd = raw.strip().lower()
        if cmd in ('q', 'quit', 'exit', '0'):
            return False
        if cmd == '1':
            self.do_stop('base')
        elif cmd == '2':
            self.do_stop('kitchen')
        elif cmd == '3':
            self.do_stop('living')
        elif cmd == 's':
            self.scan('here', waypoint=self._nearest_waypoint())
        elif cmd == 'f':
            if self.pose:
                self.flash_on = not self.flash_on
                fn = flash.flash_on if self.flash_on else flash.flash_off
                ok, detail = fn(self.pose)
                print('  flash %s: %s'
                      % ('on' if self.flash_on else 'off',
                         'ok' if ok else detail))
        elif cmd in wp.STOPS:
            self.do_stop(cmd)
        elif cmd:
            print('  unknown command %r' % raw)
        return True

    def _nearest_waypoint(self, max_dist=0.5):
        """Waypoint the robot is standing on, so a bare 's' can still verify."""
        if self.pose is None:
            return None
        best, best_d = None, max_dist
        for name, w in wp.WAYPOINTS.items():
            d = math.hypot(w['x'] - self.pose[0], w['y'] - self.pose[1])
            if d <= best_d:
                best, best_d = name, d
        return best


def _stdin_loop(node):
    print(MENU)
    while rclpy.ok():
        try:
            line = input('> ')
        except (EOFError, KeyboardInterrupt):
            break
        node._queue.put(line)
    node._queue.put('q')


def main():
    rclpy.init()
    node = RoomNav()
    if not node.wait_ready():
        print('camera or odom never came up - is the sim running?')
        node.destroy_node()
        rclpy.shutdown()
        return 1

    print('room_nav ready. camera + odom up at (%.2f, %.2f)'
          % (node.pose[0], node.pose[1]))

    if len(sys.argv) > 1:
        node.dispatch(sys.argv[1])
        node.destroy_node()
        rclpy.shutdown()
        return 0

    threading.Thread(target=_stdin_loop, args=(node,), daemon=True).start()
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)
        try:
            raw = node._queue.get_nowait()
        except queue.Empty:
            continue
        if not node.dispatch(raw):
            break
    print('bye')
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
