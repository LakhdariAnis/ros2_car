#!/usr/bin/env python3
"""Watch slam_toolbox's map -> odom correction and print the numbers for the talk.

odom is where the wheels think the car is. map -> odom is slam_toolbox's
correction on top of it. When the correction suddenly changes, slam_toolbox
has fixed its map (often at a loop closure).

Prints a line each time map -> odom jumps more than 1 cm. On Ctrl+C it prints
the drive time, the distance driven, the biggest jump and the number of jumps.
Live, or on a bag replay (ros2 bag play <bag> --clock):
  python3 slam_numbers.py --ros-args -p use_sim_time:=true
"""
import math

import rclpy
from rclpy.clock import Clock
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

JUMP = 0.01  # metres: smaller changes are normal scan-matching noise


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


class SlamNumbers(Node):
    def __init__(self):
        super().__init__('slam_numbers')
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.last_fix = None    # last map -> odom seen: (x, y, yaw)
        self.jumps = []         # size of each jump, in metres
        self.last_odom = None   # last wheel position: (x, y)
        self.distance = 0.0     # metres driven, summed from /odom
        self.first_move = self.last_move = None  # seconds
        self.waiting = 0
        self.t0 = None  # first time map -> odom was seen: times print from here
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        # Computer clock, not sim time: with no simulation there is no /clock, and the
        # "waiting" line must still print.
        self.create_timer(0.1, self.check_fix, clock=Clock())

    def on_odom(self, msg):
        p = msg.pose.pose.position
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_odom is not None:
            step = math.dist((p.x, p.y), self.last_odom)
            if step > 0.001:  # moved at least 1 mm since the last message
                self.distance += step
                self.first_move = self.first_move or t
                self.last_move = t
        self.last_odom = (p.x, p.y)

    def check_fix(self):
        try:
            tr = self.tf.lookup_transform('map', 'odom', Time()).transform
        except Exception:
            if self.waiting % 50 == 0:  # every 5 s, not 10 times a second
                self.get_logger().info('no map -> odom transform yet, waiting for slam_toolbox')
            self.waiting += 1
            return
        fix = (tr.translation.x, tr.translation.y, yaw_of(tr.rotation))
        now = self.get_clock().now().nanoseconds * 1e-9
        self.t0 = self.t0 or now
        if self.last_fix is not None:
            jump = math.dist(fix[:2], self.last_fix[:2])
            if jump > JUMP:
                turn = math.degrees(math.atan2(math.sin(fix[2] - self.last_fix[2]),
                                               math.cos(fix[2] - self.last_fix[2])))
                print(f't={now - self.t0:.1f} s  map -> odom jumped {jump * 100:.1f} cm, {turn:+.2f} deg', flush=True)
                self.jumps.append(jump)
        self.last_fix = fix

    def summary(self):
        drive = (self.last_move - self.first_move) if self.first_move else 0.0
        print(f'drive time:   {drive:.0f} s', flush=True)
        print(f'distance:     {self.distance:.1f} m', flush=True)
        print(f'biggest jump: {max(self.jumps, default=0.0) * 100:.1f} cm', flush=True)
        print(f'jumps > {JUMP * 100:.0f} cm: {len(self.jumps)}', flush=True)


def main():
    # Our own Ctrl+C: ROS's handler would shut ROS down while spin still runs.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = SlamNumbers()
    try:
        while True:  # short rounds, so Ctrl+C is seen even when no message comes
            rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        node.summary()


if __name__ == '__main__':
    main()
