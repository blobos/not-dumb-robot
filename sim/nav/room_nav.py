#!/usr/bin/env python3
"""Room navigation for the 3-area home scene.

Numbered stops, and a one-shot scan at each stop:

    ros2 run robot_gazebo room_nav.py          # interactive menu
    ros2 run robot_gazebo room_nav.py 2        # go straight to kitchen
    ros2 run robot_gazebo room_nav.py --topic-only   # background: no stdin at all
    # or, from another shell:
    ros2 topic pub --once /room_nav/request std_msgs/msg/String '{data: "3"}'

``--topic-only`` skips the stdin menu thread entirely and just spins the
``/room_nav/request`` queue, so it can be backgrounded with stdin closed
(``< /dev/null``) - no fake stdin (``tail -f /dev/null | ...``) to hold it
open. It runs until killed or sent ``q`` on the topic; a one-shot token
(``2``) and ``--topic-only`` are mutually exclusive.

Without the flag, EOF on a TTY still quits (that is how an interactive
Ctrl-D / menu session ends), but EOF on a non-TTY stdin (pipe, file,
``/dev/null``) no longer enqueues ``q``: stdin there is just absent, not a
request to quit, and the node keeps answering the topic - launch it with
``--topic-only`` when you mean that deliberately, kill it by PID when done.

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
import camera  # noqa: E402          (topic names: sim vs HiWonder stack)
import detect as colour  # noqa: E402   (waypoint verification: colour, by design)
import detector  # noqa: E402          (discovery backends: palette | yolo)
import flash  # noqa: E402
import geometry  # noqa: E402          (camera model, overridable at runtime)
import lidar  # noqa: E402             (obstacle guard: the beam is one plane)
import state as world_state  # noqa: E402
import waypoints as wp  # noqa: E402

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from PIL import Image as PILImage
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState, LaserScan
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

MENU = """
Commands
  1  return to base
  2  go to kitchen
  3  go to living room
  s  scan here (capture, flash, report)
  f  toggle flash here
  g:<object>  grasp an object (e.g. g:cup) - grasp.py
  d:<object>  drop an object (e.g. d:cup)
  q  quit
"""
# Printed once at startup instead of the menu when there is no stdin loop:
# topic-only mode, or stdin already closed/EOF on a non-TTY (where EOF no
# longer quits, see _stdin_loop).
TOPIC_ONLY_BANNER = ('room_nav: topic-only mode - no stdin menu. Send tokens '
                     'on /room_nav/request (1/2/3/s/f/q, base/kitchen/living); '
                     'kill this process or publish q to stop.')

USAGE = """usage: room_nav.py [--topic-only] [TOKEN]

  (no args)       interactive stdin menu (also answers /room_nav/request)
  TOKEN           one-shot: dispatch TOKEN (1/2/3/s/f/q or a room name) and exit
  --topic-only    background mode: no stdin thread, only /room_nav/request;
                  stays up with stdin closed (e.g. < /dev/null) until killed
                  or sent q on the topic. Mutually exclusive with TOKEN."""


def _stdin_is_tty(stream=None):
    """True only when stdin is a real terminal (guards closed/odd streams)."""
    try:
        return (stream or sys.stdin).isatty()
    except (AttributeError, OSError, ValueError):
        return False


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def stamp_s(msg):
    """Header stamp of *msg* in seconds, or None when it carries none.

    Stamp 0 is ROS's "unset", so it reads as "no age" rather than as 1970 -
    which is what makes ``lidar.check_drive`` report a scan with no stamp as
    stale instead of trusting it.
    """
    header = getattr(msg, 'header', None)
    stamp = getattr(header, 'stamp', None)
    if stamp is None:
        return None
    secs = (float(getattr(stamp, 'sec', 0))
            + float(getattr(stamp, 'nanosec', 0)) * 1e-9)
    return secs or None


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
        # Camera topic: the sim publishes /depth_cam/depth_cam, the HiWonder
        # stack publishes /depth_cam/rgb/image_raw. Resolved through
        # camera.py so either stack is an env var (ROBOT_CAMERA_TOPIC), not an
        # edit here. Logged unconditionally so a hardware run's log names the
        # topic a scan actually read - the topics differ and the difference has
        # bitten this project (Docs/Technical-Report.md Section X).
        self.camera_topic = camera.rgb_topic()
        self.create_subscription(Image, self.camera_topic, self._on_image, 10)
        print('room_nav: camera topic %s' % self.camera_topic)
        # Camera model: the projection in detect.py/geometry.py was measured in
        # the sim (0.450 m, 18.5 deg down, 640x400). Unset env = sim model, so
        # the sim path is unchanged; a hardware run passes ROBOT_CAM_* instead
        # of editing geometry.py. Logged either way: verification that runs on
        # the wrong camera model reports misses as if objects were absent.
        try:
            override = geometry.camera_from_env()
        except ValueError as exc:
            raise SystemExit('camera env var is unusable: %s' % exc)
        if override:
            model = geometry.apply_camera_params(override)
            print('room_nav: camera model overridden: height %.3f m, '
                  'pitch %.1f deg down, %dx%d, hfov %.1f deg'
                  % (model['cam_height'], math.degrees(model['pitch_down']),
                     int(model['width']), int(model['height']),
                     math.degrees(model['hfov'])))
        else:
            model = geometry.camera_params()
            print('room_nav: camera model (sim): height %.3f m, pitch %.1f '
                  'deg down, %dx%d' % (model['cam_height'],
                                       math.degrees(model['pitch_down']),
                                       int(model['width']), int(model['height'])))
        self.request_sub = self.create_subscription(
            String, '/room_nav/request', self._on_request, 10)
        # Lidar: the sim publishes the gpu_lidar on /scan (urdf/lidar.gazebo.xacro
        # -> launch/ros_ign_bridge.launch.py). Nothing read it before this, so
        # drive_to/turn_to drove blind. The topic is resolved through lidar.py
        # for the same reason the camera topic goes through camera.py - one
        # place names the sim side, ROBOT_SCAN_TOPIC overrides it - and it is
        # logged unconditionally so a hardware log names what was subscribed.
        self.scan_topic = lidar.scan_topic()
        self.laser = None
        self.scan_stamp = None
        self._sim_now = None      # newest Gazebo stamp seen (odom or scan)
        self.create_subscription(LaserScan, self.scan_topic, self._on_scan, 10)
        print('room_nav: lidar topic %s (beam plane %.3f m up, clearance %.2f m, '
              'sector +/-%.0f deg)'
              % (self.scan_topic, lidar.BEAM_HEIGHT_M, lidar.CLEARANCE_M,
                 math.degrees(lidar.SECTOR_HALF_RAD)))
        # One refusal line per refused leg (printed and logged, never one per
        # control iteration), so a drive that stops short leaves a trace even
        # when stdout is a capture file.
        self.guard_refusals = []
        self.pose = None
        self.img = None
        self.flash_on = False
        self._queue = queue.Queue()
        # Which lane produces the state written beside each scan. Colour is
        # the default and stays the default until a trained model is measured
        # better on held-out frames (sim/nav/eval_yolo.py, README section
        # "Real object detection"); this is an env var rather than a CLI flag
        # because `_parse_args` deliberately keeps the arg surface at zero or
        # one token, and because the executor calls this node with a bare
        # token.
        #
        # Verification (`detect.verify_frame`) is *not* switched by this: it
        # stays colour on purpose, see detect.py's docstring - it projects the
        # waypoint's known world positions, so it answers a different question
        # than "what is in this frame", and a YOLO model with no pose prior is
        # weaker at it, not stronger.
        self.backend = os.environ.get('ROBOT_DETECTOR_BACKEND', 'palette')
        self.weights = os.environ.get('ROBOT_YOLO_WEIGHTS')
        if self.backend == 'yolo':
            try:
                # Fail at startup, not mid-drive: a missing checkpoint should
                # stop the run before the robot moves, not silently turn every
                # later scan into an empty state.
                detector.YoloBackend(self.weights)
            except detector.BackendUnavailable as exc:
                raise SystemExit('ROBOT_DETECTOR_BACKEND=yolo is unusable: %s'
                                 % exc)
            print('state backend: yolo (%s); verification stays colour'
                  % self.weights)

    # ---------------------------------------------------------------- inputs
    def _on_odom(self, msg):
        p = msg.pose.pose.position
        self.pose = (p.x, p.y, yaw_of(msg.pose.pose.orientation))
        # /odom is the sim-clock reference for the lidar guard: it is the higher
        # rate of the two Gazebo-stamped streams (50 Hz vs the scan's 10 Hz), so
        # "how old is the newest scan" is measured against it. Both come from
        # the same clock, so the difference is a sim-time age - which is the
        # only honest window here (see RoomNav.scan_age).
        st = stamp_s(msg)
        if st is not None and (self._sim_now is None or st > self._sim_now):
            self._sim_now = st

    def _on_scan(self, msg):
        self.laser = msg
        self.scan_stamp = stamp_s(msg)
        if self._sim_now is None and self.scan_stamp is not None:
            self._sim_now = self.scan_stamp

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

    def scan_age(self):
        """Age of the newest scan in *sim* seconds, or None when unknown.

        Sim time, not wall time: the sim clock collapses when the physics jams
        (measured real-time factor 0.002 with the base wedged in a chair), so a
        wall-clock window reports a live sensor as stale exactly when the robot
        is in trouble. The newest Gazebo stamp seen on /odom (50 Hz) is the
        reference, and /scan is stamped by the same Gazebo clock - the two were
        measured 6 ms apart, so the difference is a real age and not a clock
        skew. None (no stamps at all) is reported as stale, never as fresh.
        """
        if self._sim_now is None or self.scan_stamp is None:
            return None
        return max(0.0, self._sim_now - self.scan_stamp)

    def _guard(self, verdict, what):
        """Report a refusal once: printed, logged, and kept on the node.

        Printing it matters as much as returning it: ``execute.run`` and the
        demo parse room_nav's stdout, and a drive that quietly stops short is
        the failure mode this whole change is about.
        """
        self.guard_refusals.append(dict(what=what, **verdict))
        line = '  lidar guard refused to %s: %s' % (what, verdict['reason'])
        print(line, flush=True)
        self.get_logger().warn(line)

    def turn_to(self, yaw, tol=0.05, timeout=20.0):
        end = time.time() + timeout
        guard_checked = False
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.pose is None:
                continue
            err = math.atan2(math.sin(yaw - self.pose[2]),
                             math.cos(yaw - self.pose[2]))
            if abs(err) < tol:
                break
            if not guard_checked:
                # A rotation sweeps the base's circumscribed circle, so this is
                # the whole scan, not one sector. Checked once per turn: the
                # obstacle does not move while the base rotates in place, and
                # the check costs a scan age read.
                verdict = lidar.check_turn(self.laser, self.scan_age(),
                                           topic=self.scan_topic)
                guard_checked = True
                if verdict['status'] not in ('ok', 'uncovered'):
                    self._guard(verdict, 'turn to %.0f deg' % math.degrees(yaw))
                    self._stop()
                    return self.pose
            tw = Twist()
            tw.angular.z = max(-1.0, min(1.0, 1.5 * err))
            self.cmd.publish(tw)
        self._stop()
        return self.pose

    def drive_to(self, tx, ty, tol=0.06, timeout=90.0, guard=True):
        """Drive to (tx, ty). Returns the pose reached, refused or not.

        Guarded by the lidar beam: every iteration asks ``lidar.check_drive``
        about the direction the base is actually about to move in, and stops if
        something is inside the clearance, if the scan is missing, or if it is
        stale. The refusal is printed and recorded - never a silent short stop.
        ``guard=False`` skips the check for callers that must not be refused.
        """
        end = time.time() + timeout
        refused = None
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
            bx, by = c * vx - s * vy, s * vx + c * vy
            if guard:
                verdict = lidar.check_drive(self.laser, bx, by, self.scan_age(),
                                            topic=self.scan_topic)
                if verdict['status'] not in ('ok', 'uncovered'):
                    refused = verdict
                    self._guard(verdict, 'drive to (%.2f, %.2f)' % (tx, ty))
                    break
            tw = Twist()
            tw.linear.x = bx
            tw.linear.y = by
            self.cmd.publish(tw)
        self._stop()
        if refused is not None:
            # Say where it stopped, so the caller can see how short it is.
            if self.pose is not None:
                print('  stopped at (%.2f, %.2f) - %.2f m short of (%.2f, %.2f)'
                      % (self.pose[0], self.pose[1],
                         math.hypot(tx - self.pose[0], ty - self.pose[1]),
                         tx, ty), flush=True)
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
                # Verification stays colour: it projects the waypoint's known
                # world positions and scores colour in that window, so it
                # answers "is the thing where the map says" - a question a
                # pose-free detector is not better at. See detect.py.
                results = colour.verify_frame(self.img, waypoint, self.pose)
                print(colour.summarise(results))
            # The world state a decision model consumes, written beside the
            # frame so an external planner can read it without re-running CV.
            known = waypoint in wp.WAYPOINTS
            room = wp.WAYPOINTS[waypoint]['room'] if known else None
            # Pass the waypoint's expectation through so a discovery miss is
            # reported as "expected but not seen" rather than as absence.
            expect = wp.WAYPOINTS[waypoint]['expect'] if known else None
            try:
                st = world_state.build(self.img, room=room, expect=expect,
                                       backend=self.backend,
                                       weights=self.weights)
            except detector.BackendUnavailable as exc:
                # The constructor already proved the backend usable, so this
                # can only be a runtime failure (e.g. weights deleted mid-run).
                # Say so rather than writing an empty state that would read as
                # "no objects here" to a decision model.
                print('  state backend %r failed: %s' % (self.backend, exc))
                return path
            self.publish_state(label, st)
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
        refused_before = len(self.guard_refusals)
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
        # A scan from a pose the guard refused is a scan from somewhere else:
        # say so, rather than letting "at <waypoint> - whole surface in one
        # frame" stand for a stop the robot never reached.
        if len(self.guard_refusals) > refused_before:
            print('  WARNING: %d drive/turn refusal(s) on the way to %s - the '
                  'scan(s) above were taken from where the robot actually '
                  'stopped, not the waypoint'
                  % (len(self.guard_refusals) - refused_before, name),
                  flush=True)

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
        elif cmd.startswith(('g:', 'd:')):
            # Grasp/drop tokens (option (b)'s hand-drivable spelling):
            # delegate the whole sequence to grasp.py - this file only
            # routes, exactly as 's'/'f' route to scan/flash helpers.
            # grasp.py prints "grasp pickup: {...}" / "grasp drop: {...}",
            # which execute.run parses as the verdict.
            import grasp as grasp_mod
            verb, _, obj = cmd.partition(':')
            obj = obj.strip()
            if not obj:
                print('  grasp: no object in %r' % cmd)
            else:
                fn = grasp_mod.grasp if verb == 'g' else grasp_mod.drop
                res = fn(obj)
                print('grasp %s: %s' % ('pickup' if verb == 'g' else 'drop',
                                       res), flush=True)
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


def _queue_loop(node):
    """Spin and dispatch whatever arrives on the queue; stop on 'q'/shutdown.

    Shared by the interactive and topic-only modes. Returns when dispatch
    says quit (q/quit/exit/0 from either stdin or the topic) or rclpy stops.
    """
    while rclpy.ok():
        # 'q' (or Ctrl-D/Ctrl-C at the menu) shuts rclpy down on the main
        # thread while a dispatch is still running on this one; without the
        # guard the next spin_once raises RCLError ("context is not valid")
        # instead of the process exiting cleanly. Guarding every spin keeps
        # a quit that lands mid-scan a quick exit, not a traceback.
        if rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
        try:
            raw = node._queue.get_nowait()
        except queue.Empty:
            continue
        if not rclpy.ok():
            break
        if not node.dispatch(raw):
            break


def _stdin_loop(node):
    print(MENU)
    # Remember at entry: a TTY can lose/gain nothing, but a pipe that hits
    # EOF is gone for good. Only a TTY EOF (Ctrl-D at the menu) means quit;
    # EOF on a non-TTY (backgrounded with stdin closed, e.g. < /dev/null, or
    # docker exec without -i) must not enqueue 'q', or the node dies the
    # moment it starts. KeyboardInterrupt always means quit: a human asked.
    interactive = _stdin_is_tty()
    while rclpy.ok():
        try:
            line = input('> ')
        except KeyboardInterrupt:
            break
        except EOFError:
            if interactive:
                break
            print(TOPIC_ONLY_BANNER, flush=True)
            return  # stdin is done; the topic queue keeps the node alive
        node._queue.put(line)
    node._queue.put('q')


def _parse_args(argv=None):
    """(token, topic_only, error) for argv; error is a usage string or None.

    Deliberately not argparse: the pre-existing surface is zero or one
    positional token, and anything unrecognised used to be dispatched as a
    (probably unknown) token. Keep that for plain tokens, but claim the two
    spellings a human means as a flag: --topic-only and -h/--help.
    """
    args = list(sys.argv[1:] if argv is None else argv)
    topic_only = False
    token = None
    for arg in args:
        if arg == '--topic-only':
            if topic_only:
                return None, False, USAGE
            topic_only = True
        elif arg in ('-h', '--help'):
            return None, False, USAGE
        elif arg.startswith('-'):
            return None, False, USAGE
        elif token is None:
            token = arg
        else:
            return None, False, USAGE
    if topic_only and token is not None:
        return None, False, ('room_nav: --topic-only cannot be combined with '
                             'a one-shot token\n' + USAGE)
    return token, topic_only, None


def main(argv=None):
    # Background/topic-only runs log to a file, where stdout is block-buffered
    # and progress ("captured ...", the state dump) would sit invisible until
    # the buffer fills or the process exits. Line-buffer it; on a TTY this is
    # already the default, so interactive behaviour is unchanged.
    try:
        sys.stdout.reconfigure(line_buffering=True)
    except (AttributeError, OSError, ValueError):
        pass
    token, topic_only, error = _parse_args(argv)
    if error is not None:
        print(error, file=sys.stderr)
        return 2
    rclpy.init()
    node = RoomNav()
    if not node.wait_ready():
        print('camera or odom never came up - is the sim running?')
        node.destroy_node()
        rclpy.shutdown()
        return 1

    # flush: in topic-only/background mode stdout is usually a log file,
    # where prints are block-buffered and "ready" would sit invisible.
    print('room_nav ready. camera + odom up at (%.2f, %.2f)'
          % (node.pose[0], node.pose[1]), flush=True)

    if token is not None:
        # One-shot: unchanged. Dispatch sys.argv[1]'s token and exit;
        # the stdin thread is never started on this path.
        node.dispatch(token)
        node.destroy_node()
        rclpy.shutdown()
        return 0

    if topic_only:
        # Background mode: no stdin thread at all, so closed stdin cannot
        # kill us. Spin the request queue until killed or sent q.
        print(TOPIC_ONLY_BANNER, flush=True)
    else:
        threading.Thread(target=_stdin_loop, args=(node,),
                         daemon=True).start()
    _queue_loop(node)
    print('bye')
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
