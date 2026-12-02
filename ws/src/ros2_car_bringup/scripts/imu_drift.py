#!/usr/bin/env python3
"""Fake gyro drift, for showing a loop closure in the talk (simulation only).

Gazebo's IMU is perfect, so the car never drifts and slam_toolbox has nothing
to fix. This relay adds a constant turn rate to /imu/data, like a cheap,
badly calibrated gyro, and publishes it on /imu/data_drift for the EKF.
Started by sim.launch.py when imu_drift:=<deg/s> is not 0.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


class ImuDrift(Node):
    def __init__(self):
        super().__init__('imu_drift')
        self.bias = math.radians(self.declare_parameter('deg_per_s', 0.0).value)
        self.pub = self.create_publisher(Imu, '/imu/data_drift', 10)
        self.create_subscription(Imu, '/imu/data', self.on_imu, qos_profile_sensor_data)

    def on_imu(self, msg):
        msg.angular_velocity.z += self.bias
        self.pub.publish(msg)


def main():
    rclpy.init()
    rclpy.spin(ImuDrift())


if __name__ == '__main__':
    main()
