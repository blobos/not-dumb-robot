#!/usr/bin/env python3
"""Demonstrate that the robot camera can see the scene's objects.

Drives the JetRover to the kitchen table and to the living-room couch, poses the
arm so the camera looks slightly down at each surface, and writes a PNG per stop.

Run inside the container while the scene is up:

    ros2 launch robot_gazebo home_3areas.launch.py      # terminal 1
    python3 sim/capture_views.py                        # terminal 2
"""
import math
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Image
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from PIL import Image as PILImage

# Camera ends up ~0.45 m up, pitched ~30 deg down: the sweet spot for looking at
# a 0.28 m table top and a 0.22 m couch seat without losing the room context.
ARM_LOOK_DOWN = dict(joint1=0.0, joint2=0.95, joint3=-0.55, joint4=1.50,
                     joint5=0.0)


class SceneCamera(Node):
    def __init__(self):
        super().__init__('scene_camera')
        self.cmd = self.create_publisher(Twist, '/controller/cmd_vel', 10)
        self.arm = self.create_publisher(
            JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Image, '/depth_cam/depth_cam', self.on_img, 10)
        self.pose = None
        self.img = None

    def on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.pose = (p.x, p.y,
                     math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                1.0 - 2.0 * (q.y * q.y + q.z * q.z)))

    def on_img(self, msg):
        self.img = np.frombuffer(bytes(msg.data), np.uint8).reshape(
            msg.height, msg.width, 3)

    def spin(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.03)

    def wait_for(self, cond, timeout=25.0):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if cond():
                return True
        return False

    def look_down(self):
        traj = JointTrajectory()
        traj.joint_names = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
        point = JointTrajectoryPoint()
        point.positions = [ARM_LOOK_DOWN[n] for n in traj.joint_names]
        point.time_from_start.sec = 2
        traj.points = [point]
        for _ in range(8):
            self.arm.publish(traj)
            self.spin(0.1)
        self.spin(5.0)

    def goto(self, tx, ty, yaw, tol=0.05, timeout=60.0):
        # Drive in two stages so the mecanum base never has to translate and
        # rotate at once across a doorway: settle yaw first, then close range.
        self.goto_yaw(yaw, timeout=timeout / 3)
        start = time.time()
        while time.time() < start + timeout:
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.pose is None:
                continue
            x, y, cur_yaw = self.pose
            ex, ey = tx - x, ty - y
            dist = math.hypot(ex, ey)
            err_yaw = math.atan2(math.sin(yaw - cur_yaw),
                                 math.cos(yaw - cur_yaw))
            if dist <= tol and abs(err_yaw) < 0.04:
                break
            tw = Twist()
            if dist > tol:
                c, s = math.cos(-cur_yaw), math.sin(-cur_yaw)
                vx, vy = 0.3 * ex / dist, 0.3 * ey / dist
                tw.linear.x = c * vx - s * vy
                tw.linear.y = s * vx + c * vy
            tw.angular.z = max(-1.0, min(1.0, 1.5 * err_yaw))
            self.cmd.publish(tw)
        for _ in range(20):
            self.cmd.publish(Twist())
            self.spin(0.04)
        if self.pose:
            print('  at %.2f, %.2f (want %.2f, %.2f)'
                  % (self.pose[0], self.pose[1], tx, ty))

    def goto_yaw(self, yaw, timeout=20.0):
        start = time.time()
        while time.time() < start + timeout:
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.pose is None:
                continue
            err = math.atan2(math.sin(yaw - self.pose[2]),
                             math.cos(yaw - self.pose[2]))
            if abs(err) < 0.04:
                return
            tw = Twist()
            tw.angular.z = max(-1.0, min(1.0, 1.5 * err))
            self.cmd.publish(tw)
        self.cmd.publish(Twist())

    def shot(self, path):
        if self.img is None:
            print('no image yet, skipping', path)
            return
        PILImage.fromarray(self.img).save(path)
        print('wrote', path)


def main():
    out_dir = os.environ.get('CAPTURE_DIR', os.getcwd())
    rclpy.init()
    node = SceneCamera()
    node.wait_for(lambda: node.pose is not None)
    node.wait_for(lambda: node.img is not None)

    node.look_down()

    node.goto(0.0, 0.0, math.pi)
    node.goto(-3.4, 0.0, math.pi)
    node.shot(os.path.join(out_dir, 'kitchen_table.png'))

    node.goto(2.6, 0.0, 0.0)
    node.goto(4.5, 0.2, -math.pi / 2)
    node.shot(os.path.join(out_dir, 'living_couch.png'))

    node.goto(4.5, -0.2, math.pi / 2)
    node.shot(os.path.join(out_dir, 'living_tv.png'))

    node.goto(2.6, 0.0, math.pi)
    node.goto(0.6, 0.55, math.pi / 2)
    node.shot(os.path.join(out_dir, 'base_area.png'))

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()