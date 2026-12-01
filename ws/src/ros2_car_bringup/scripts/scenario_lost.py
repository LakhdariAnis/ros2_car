#!/usr/bin/env python3
"""Scenarios 4 and 5: the car is lost, and finds itself again.

The car starts in printer bay 2, facing the back wall. AMCL is told "no idea"
(/reinitialize_global_localization), so its guesses spread over the whole map.
  lidar only: the car turns slowly in place until the guesses collapse to one.
  --aruco:    the car stays still and looks at the marker on the back wall;
              aruco_relocalize puts the guesses in the right place at once.
Either way: PASS when AMCL's belief ends within `tol` metres of Gazebo's true pose.
Run with localization.launch.py (x, y, yaw of bay_2) already started.
"""
import argparse
import math
import subprocess
import sys

import rclpy
from geometry_msgs.msg import Twist
from nav2_msgs.msg import ParticleCloud  # Jazzy's AMCL: particles with a pose and a weight
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformListener


class Lost(Node):
    def __init__(self, aruco):
        super().__init__('scenario_lost', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.aruco = aruco
        self.truth = self.spread = None
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.create_subscription(Odometry, '/ground_truth', lambda m: setattr(
            self, 'truth', (m.pose.pose.position.x, m.pose.pose.position.y)), 10)
        self.create_subscription(ParticleCloud, '/particle_cloud', self.on_cloud,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.reinit = self.create_client(Empty, '/reinitialize_global_localization')
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status = self.create_publisher(
            String, '/scenario_status', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def say(self, text):
        self.status.publish(String(data=text))
        print(text, flush=True)

    def on_cloud(self, m):
        pts = [(p.pose.position.x, p.pose.position.y) for p in m.particles]
        n = len(pts)
        if n:
            mx = sum(x for x, _ in pts) / n
            my = sum(y for _, y in pts) / n
            self.spread = math.sqrt(sum((x - mx) ** 2 + (y - my) ** 2 for x, y in pts) / n)  # metres; 0 = all guesses on one spot

    def spin_for(self, seconds, turn=0.0):
        end = self.get_clock().now().nanoseconds + seconds * 1e9
        while rclpy.ok() and self.get_clock().now().nanoseconds < end:
            if turn:
                t = Twist()
                t.angular.z = turn
                self.cmd.publish(t)
            rclpy.spin_once(self, timeout_sec=0.05)

    def error(self):
        """Distance in m between AMCL's belief and the truth, or inf if not known yet."""
        try:
            t = self.tf.lookup_transform('map', 'base_link', Time()).transform.translation
        except Exception:
            return float('inf')
        return math.dist((t.x, t.y), self.truth) if self.truth else float('inf')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--aruco', action='store_true')
    ap.add_argument('--tol', type=float, default=0.3)
    ap.add_argument('--timeout', type=float, default=120.0, help='seconds of simulation')
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    node = Lost(args.aruco)
    if not node.reinit.wait_for_service(timeout_sec=120.0):
        print('FAIL  AMCL is not running')
        return 1
    node.spin_for(2.0)  # let the sim and AMCL settle
    node.say('AMCL has no idea where the car is: guesses everywhere')
    node.reinit.call_async(Empty.Request())
    node.spin_for(1.0)
    start_err = node.error()
    print(f'belief after "no idea": {start_err:.2f} m from the truth, spread {node.spread}', flush=True)
    marker = None
    if args.aruco:
        # Show the lost state first, then let the car use the marker: the node starts only now,
        # or it would fix the pose before the guesses were ever scattered.
        node.say('Lost: the guesses are everywhere')
        node.spin_for(4.0)
        marker = subprocess.Popen(['ros2', 'run', 'ros2_car_nav', 'aruco_relocalize'])
    t0 = node.get_clock().now().nanoseconds
    while rclpy.ok() and (node.get_clock().now().nanoseconds - t0) / 1e9 < args.timeout:
        if args.aruco:
            node.say('The car sees the marker on the wall...')
            node.spin_for(1.0)
        else:
            node.say(f'The car turns and compares walls. Guesses spread: {node.spread or 0:.1f} m')
            node.spin_for(1.0, turn=0.4)
        if node.spread is not None and node.spread < 0.3 and node.error() < args.tol:
            break
    node.spin_for(1.0)
    if marker:
        marker.terminate()
    err = node.error()
    ok = err < args.tol
    node.say('Found! The guesses collapsed on the true spot' if ok else 'Still lost')
    print(f"{'PASS' if ok else 'FAIL'}  belief {err:.2f} m from the truth (needs less than {args.tol}), "
          f"{(node.get_clock().now().nanoseconds - t0) / 1e9:.0f} s", flush=True)
    return 0 if ok else 1


if __name__ == '__main__':
    code = main()
    rclpy.try_shutdown()
    sys.exit(code)
