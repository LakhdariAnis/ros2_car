#!/usr/bin/env python3
"""Put the car in the wrong place on the map, then measure how it comes back.

Simulation only: it reads the true pose from Gazebo (/ground_truth), which a
real car does not have. It sends AMCL a confident but wrong pose on
/initialpose (the truth moved by dx, dy), then compares AMCL's belief
(the map -> base_link transform) with the truth for `wait` seconds.

Usage: wrong_place.py [dx] [dy] [--wait S] [--tol M]   (default 1.0 0.0, 30 s, 0.2 m)
Prints the error before, the worst error, when it came back, and at the end,
then
PASS if the final error is below tol, else FAIL (exit code 1).
"""
import argparse
import math
import sys

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


class WrongPlace(Node):
    def __init__(self):
        super().__init__('wrong_place', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.truth = None
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.create_subscription(Odometry, '/ground_truth', self.on_truth, 10)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

    def on_truth(self, msg):
        p = msg.pose.pose
        self.truth = (p.position.x, p.position.y, yaw_of(p.orientation))

    def error(self):
        """Distance between AMCL's belief and the truth, or None if not known yet."""
        try:
            t = self.tf.lookup_transform('map', 'base_link', Time())
        except Exception:
            return None
        if self.truth is None:
            return None
        p = t.transform.translation
        return math.hypot(p.x - self.truth[0], p.y - self.truth[1])

    def wait_for(self, seconds, until=lambda: False):
        end = self.get_clock().now().nanoseconds + seconds * 1e9
        while rclpy.ok() and self.get_clock().now().nanoseconds < end and not until():
            rclpy.spin_once(self, timeout_sec=0.1)

    def send_wrong(self, dx, dy):
        x, y, yaw = self.truth
        msg = PoseWithCovarianceStamped()
        msg.header.stamp, msg.header.frame_id = self.get_clock().now().to_msg(), 'map'
        msg.pose.pose.position.x, msg.pose.pose.position.y = x + dx, y + dy
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        # Small spread: AMCL is sure of the wrong spot, like after a bad click.
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.05 ** 2
        msg.pose.covariance[35] = math.radians(3) ** 2
        self.pub.publish(msg)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('dx', type=float, nargs='?', default=1.0)
    ap.add_argument('dy', type=float, nargs='?', default=0.0)
    ap.add_argument('--wait', type=float, default=30.0, help='seconds (sim time) to watch')
    ap.add_argument('--tol', type=float, default=0.2, help='m, final error for PASS')
    args = ap.parse_args()

    rclpy.init()
    node = WrongPlace()
    while node.get_clock().now().nanoseconds == 0:  # sim time not received yet
        rclpy.spin_once(node, timeout_sec=0.1)
    node.wait_for(30, lambda: node.error() is not None)
    if node.error() is None:
        print('FAIL: no /ground_truth or no map -> base_link transform (is AMCL running?)')
        sys.exit(1)
    print(f'before: belief is {node.error():.2f} m from the truth')
    while node.pub.get_subscription_count() == 0:  # AMCL must hear it
        node.wait_for(0.2)
    node.send_wrong(args.dx, args.dy)
    print(f'wrong pose sent: the truth moved by {args.dx} m, {args.dy} m')

    start = node.get_clock().now().nanoseconds
    worst, back_after = 0.0, None
    while rclpy.ok() and node.get_clock().now().nanoseconds - start < args.wait * 1e9:
        node.wait_for(0.2)
        worst = max(worst, node.error())
        if back_after is None and worst > args.tol and node.error() < args.tol:
            back_after = (node.get_clock().now().nanoseconds - start) / 1e9
            print(f'worst {worst:.2f} m, back within {args.tol} m after {back_after:.1f} s')
    final = node.error()
    print(f'after {args.wait:.0f} s: belief is {final:.3f} m from the truth')
    print('PASS' if final < args.tol else 'FAIL')
    sys.exit(0 if final < args.tol else 1)


if __name__ == '__main__':
    main()
