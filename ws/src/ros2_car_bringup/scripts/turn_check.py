#!/usr/bin/env python3
"""Measure how well the car knows where it is.

The car spins 360 degrees, then drives a square, steering only by what it
believes (odom_topic). After each part it compares that belief with the true
pose from Gazebo (/ground_truth) and prints the heading and position error.

Run with the simulation already started:
  ros2 run ros2_car_bringup turn_check.py
  ros2 run ros2_car_bringup turn_check.py --ros-args -p odom_topic:=/odom -p laps:=2
"""
import math

import rclpy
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


def relative(start, now):
    """Where `now` is, seen from `start` (x forward, y left, yaw)."""
    dx, dy = now[0] - start[0], now[1] - start[1]
    c, s = math.cos(start[2]), math.sin(start[2])
    return c * dx + s * dy, -s * dx + c * dy, wrap(now[2] - start[2])


class TurnCheck(Node):
    def __init__(self):
        super().__init__('turn_check', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.odom_topic = self.declare_parameter('odom_topic', '/odometry/filtered').value
        side = self.declare_parameter('side', 1.0).value  # m, misses the tool cart south of the garage start
        laps = self.declare_parameter('laps', 1).value
        self.spin = self.declare_parameter('spin', True).value
        self.v = self.declare_parameter('speed', 0.5).value  # m/s
        self.w = self.declare_parameter('turn_speed', 1.0).value  # rad/s

        # The plan: one full turn left, then the square, turning right at each corner.
        self.plan = ([('turn', 2 * math.pi, 'after the 360 degree turn')] if self.spin else [])
        for lap in range(laps):
            for corner in range(4):
                label = f'after square lap {lap + 1}' if corner == 3 else None
                self.plan += [('drive', side, None), ('turn', -math.pi / 2, label)]

        self.est = self.truth = None
        self.create_subscription(Odometry, self.odom_topic, self.on_est, 10)
        self.create_subscription(Odometry, '/ground_truth', self.on_truth, 10)
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.step = -1
        self.done = False
        self.settle_until = None
        self.results = []
        self.create_timer(0.05, self.tick)

    def on_est(self, msg):
        now = pose2d(msg)
        if self.est is not None:
            self.turned += wrap(now[2] - self.est[2])  # unwrapped: counts past 180
        else:
            self.turned = 0.0
        self.est = now

    def on_truth(self, msg):
        self.truth = pose2d(msg)

    def send(self, v=0.0, w=0.0):
        t = Twist()
        t.linear.x, t.angular.z = v, w
        self.cmd.publish(t)

    def start_segment(self):
        self.step += 1
        if self.step == len(self.plan):
            self.send()
            self.done = True
            return
        self.seg_est = self.est
        self.seg_turned = self.turned
        self.seg_start = self.get_clock().now()

    def tick(self):
        if self.est is None or self.truth is None:
            return
        if self.step == -1:
            self.get_logger().info(f'Comparing {self.odom_topic} with /ground_truth')
            self.start_est, self.start_truth = self.est, self.truth
            self.start_segment()
            return
        if self.done:
            return
        now = self.get_clock().now()
        if self.settle_until is not None:  # stopped, let the car come to rest
            if now < self.settle_until:
                self.send()
                return
            self.settle_until = None
            self.report(self.plan[self.step][2])
            self.start_segment()
            return
        kind, target, _ = self.plan[self.step]
        if (now - self.seg_start).nanoseconds > 40e9:
            self.get_logger().warn(f'{kind} {target:.2f} timed out, moving on')
            remaining = 0.0
        elif kind == 'turn':
            remaining = target - (self.turned - self.seg_turned)
            w = max(-self.w, min(self.w, 2.0 * remaining))
            self.send(0.0, math.copysign(max(abs(w), 0.15), remaining))
            remaining = abs(remaining) - 0.005
        else:
            x, y, yaw = relative(self.seg_est, self.est)
            remaining = target - x
            v = max(0.05, min(self.v, 1.0 * remaining))
            self.send(v, -2.0 * yaw)  # hold the heading the segment started with
            remaining -= 0.005
        if remaining <= 0:
            self.send()
            self.settle_until = now + rclpy.duration.Duration(seconds=1.0)

    def report(self, label):
        if label is None:
            return
        e = relative(self.start_est, self.est)
        t = relative(self.start_truth, self.truth)
        heading = math.degrees(wrap(e[2] - t[2]))
        position = math.hypot(e[0] - t[0], e[1] - t[1])
        self.results.append((label, heading, position))
        self.get_logger().info(f'{label}: heading error {heading:+.2f} deg, '
                               f'position error {position:.3f} m')


def main():
    rclpy.init()
    node = TurnCheck()
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.send()
    print(f'\nResult ({node.odom_topic} vs /ground_truth):')
    for label, heading, position in node.results:
        print(f'  {label:28s} heading error {heading:+6.2f} deg   position error {position:.3f} m')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
