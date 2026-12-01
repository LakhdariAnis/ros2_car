#!/usr/bin/env python3
"""Send the car to each station of a world through Nav2 and say PASS or FAIL.

Goals come from stations in worlds/<world>.yaml, in the order set by ORDER,
then back to the start, so the next run begins at the same spot. The same
order every run makes it the demo drive too (step 205c).
A goal passes when Nav2 says SUCCEEDED and Gazebo's true pose (/ground_truth)
is within `tol` metres of the goal. It fails when Nav2 aborts, when the goal
takes longer than `timeout` seconds, or when Nav2 is not running.
Exit code 0 only when every goal passes.

Run with nav.launch.py already started:
  python3 ~/ws/src/ros2_car_bringup/scripts/drive_test.py
  python3 ~/ws/src/ros2_car_bringup/scripts/drive_test.py --ros-args -p timeout:=300.0
"""
import math
import os
import sys
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter

ORDER = ['dock', 'desk', 'bench', 'printers', 'start']  # far apart, so each drive is a real one


class DriveTest(Node):
    def __init__(self):
        super().__init__('drive_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
        world = self.declare_parameter('world', 'garage').value
        self.timeout = self.declare_parameter('timeout', 600.0).value  # seconds per goal
        self.tol = self.declare_parameter('tol', 0.4).value  # metres, true pose to goal
        with open(os.path.join(get_package_share_directory('ros2_car_description'),
                               'worlds', f'{world}.yaml')) as f:
            facts = yaml.safe_load(f)
        stations = {**facts['stations'], 'start': facts['start']}
        self.facts, self.stations = facts, stations
        self.goals = [(n, stations[n]) for n in ORDER if n in stations]
        self.truth = None
        self.create_subscription(Odometry, '/ground_truth', self.on_truth, 10)
        self.client = ActionClient(self, NavigateToPose, '/navigate_to_pose')

    def on_truth(self, msg):
        p = msg.pose.pose.position
        self.truth = (p.x, p.y)

    def wait(self, future, deadline):
        while not future.done() and time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            self.tick()
        return future.done()

    def tick(self):
        """Called while a goal runs. Subclasses use it, e.g. to drop a box."""

    def drive(self, g):
        """Return (ok, text)."""
        msg = NavigateToPose.Goal()
        msg.pose = PoseStamped()
        msg.pose.header.frame_id = 'map'
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(g['x']), float(g['y'])
        msg.pose.pose.orientation.z = math.sin(g['yaw'] / 2)
        msg.pose.pose.orientation.w = math.cos(g['yaw'] / 2)
        start = time.time()
        deadline = start + self.timeout
        send = self.client.send_goal_async(msg)
        if not self.wait(send, deadline) or not send.result().accepted:
            return False, 'goal not accepted'
        handle = send.result()
        result = handle.get_result_async()
        if not self.wait(result, deadline):
            handle.cancel_goal_async()
            return False, f'timeout after {self.timeout:.0f} s'
        status = result.result().status
        took = time.time() - start
        if status != GoalStatus.STATUS_SUCCEEDED:
            return False, f'Nav2 ended with status {status} (4 = succeeded, 6 = aborted)'
        for _ in range(10):  # take a fresh /ground_truth sample
            rclpy.spin_once(self, timeout_sec=0.1)
        err = math.dist(self.truth, (g['x'], g['y'])) if self.truth else float('inf')
        if err > self.tol:
            return False, f'Nav2 says arrived, but the car is {err:.2f} m from the goal'
        return True, f'{took:.0f} s, {err:.2f} m from the goal'


def main():
    rclpy.init()
    node = DriveTest()
    if not node.client.wait_for_server(timeout_sec=15.0):
        print('FAIL  Nav2 is not running (no /navigate_to_pose after 15 s)')
        return 1
    failed = 0
    for name, g in node.goals:
        ok, text = node.drive(g)
        print(f"{'PASS' if ok else 'FAIL'}  {name} ({g['x']}, {g['y']}): {text}", flush=True)
        failed += not ok
    print(f'{len(node.goals) - failed} of {len(node.goals)} goals passed')
    return 1 if failed else 0


if __name__ == '__main__':
    code = main()
    rclpy.try_shutdown()
    sys.exit(code)
