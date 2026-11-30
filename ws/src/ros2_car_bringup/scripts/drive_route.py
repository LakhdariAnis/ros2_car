#!/usr/bin/env python3
"""Drive the mapping loop of a world by script, instead of by keyboard.

Reads loop_route from worlds/<world>.yaml and visits each point in order: turn
on the spot to face it, then drive straight to it. Slow and with short stops,
like the keyboard rule "short moves, slow turns, stop between".

It steers by the true pose from Gazebo (/ground_truth), so it stays on the
route the yaml says is clear. slam_toolbox still draws the map only from the
lidar and the odometry, the same as when you drive by hand.

Run with mapping.launch.py already started:
  ros2 run ros2_car_bringup drive_route.py
  ros2 run ros2_car_bringup drive_route.py --ros-args -p world:=garage -p speed:=0.3
"""
import math
import os

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter


def wrap(a):
    """Angle in -pi..pi."""
    return math.atan2(math.sin(a), math.cos(a))


def pose2d(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


class DriveRoute(Node):
    def __init__(self):
        super().__init__('drive_route', parameter_overrides=[Parameter('use_sim_time', value=True)])
        world = self.declare_parameter('world', 'garage').value
        self.v = self.declare_parameter('speed', 0.3).value  # m/s
        self.w = self.declare_parameter('turn_speed', 0.4).value  # rad/s, slow so scans keep up
        with open(os.path.join(get_package_share_directory('ros2_car_description'),
                               'worlds', f'{world}.yaml')) as f:
            self.route = [(p['x'], p['y']) for p in yaml.safe_load(f)['loop_route']]
        self.pose = None
        self.i = 0
        self.mode = 'turn'
        self.pause_until = None
        self.done = False
        self.create_subscription(Odometry, '/ground_truth', self.on_truth, 10)
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_timer(0.05, self.tick)

    def on_truth(self, msg):
        self.pose = pose2d(msg)

    def send(self, v=0.0, w=0.0):
        t = Twist()
        t.linear.x, t.angular.z = v, w
        self.cmd.publish(t)

    def stop_for(self, seconds):
        self.send()
        self.pause_until = self.get_clock().now() + rclpy.duration.Duration(seconds=seconds)

    def tick(self):
        if self.pose is None or self.done:
            return
        if self.pause_until is not None:
            if self.get_clock().now() < self.pause_until:
                self.send()
                return
            self.pause_until = None
        gx, gy = self.route[self.i]
        x, y, yaw = self.pose
        dist = math.hypot(gx - x, gy - y)
        err = wrap(math.atan2(gy - y, gx - x) - yaw)
        if self.mode == 'turn':
            if abs(err) < 0.03:
                self.mode = 'drive'
                self.stop_for(1.0)
                return
            self.send(0.0, math.copysign(max(0.1, min(self.w, 1.5 * abs(err))), err))
        else:
            if dist < 0.1:
                self.get_logger().info(f'point {self.i + 1}/{len(self.route)} ({gx}, {gy}) reached')
                self.i += 1
                self.mode = 'turn'
                if self.i == len(self.route):
                    self.send()
                    self.done = True
                    return
                self.stop_for(2.0)
                return
            # Small heading fixes while driving; slow down near the point.
            self.send(max(0.08, min(self.v, 0.8 * dist)), max(-0.3, min(0.3, 1.5 * err)))


def main():
    rclpy.init()
    node = DriveRoute()
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.send()
    node.get_logger().info('route done, back at the start')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
