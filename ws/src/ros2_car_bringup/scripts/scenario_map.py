#!/usr/bin/env python3
"""Scenario 1: the car drives the loop route by itself while slam_toolbox draws the map.

Reuses DriveRoute from drive_route.py. At the end it checks that the car is
back near the start and that the map has grown (many free cells).
Run with mapping.launch.py already started.
"""
import math
import sys

import rclpy
from drive_route import DriveRoute
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

MIN_FREE_CELLS = 20000  # at 5 cm per cell: 50 m2 of floor seen. The garage floor is about 190 m2.


def main():
    rclpy.init()
    node = DriveRoute()
    status = node.create_publisher(String, '/scenario_status',
                                   QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    free = [0]

    def on_map(m):
        free[0] = sum(1 for c in m.data if c == 0)
        status.publish(String(data=f'Map grows: {free[0] * m.info.resolution ** 2:.0f} m2 of floor seen'))

    node.create_subscription(OccupancyGrid, '/map', on_map, 1)
    status.publish(String(data='The car drives the loop by itself'))
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.send()
    for _ in range(30):  # let the last scans reach the map
        rclpy.spin_once(node, timeout_sec=0.1)
    # Final check against Gazebo's true pose (the route ends at the start, 0, 0).
    err = math.dist(node.pose[:2], (0.0, 0.0))
    ok = err < 0.5 and free[0] > MIN_FREE_CELLS
    print(f"{'PASS' if ok else 'FAIL'}  route done {err:.2f} m from the start, {free[0]} free map cells "
          f"(needs more than {MIN_FREE_CELLS})", flush=True)
    status.publish(String(data='Loop done, map complete'))
    return 0 if ok else 1


if __name__ == '__main__':
    code = main()
    rclpy.try_shutdown()
    sys.exit(code)
