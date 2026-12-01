#!/usr/bin/env python3
"""Record the Gazebo 3D view of a scenario to an mp4, without any window.

Needs the spectator camera (config/spectator.sdf) in the world and its bridge:
scenario.launch.py video3d:=true starts all three. The pictures are Gazebo's own
3D render. The scenario title and status line are drawn on top.

  ros2 run ros2_car_bringup scenario_record_3d.py --ros-args -p out:=/home/dev/ws/recordings/x.mp4
The file is finished when the node is stopped (Ctrl+C or the launch ends).
"""
import os

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Image
from std_msgs.msg import String

FPS = 10  # the camera's update_rate in spectator.sdf


class Record3D(Node):
    def __init__(self):
        super().__init__('scenario_record_3d', parameter_overrides=[Parameter('use_sim_time', value=True)])
        out = self.declare_parameter('out', '/home/dev/ws/recordings/scenario_3d.mp4').value
        self.title = f"Scenario {self.declare_parameter('number', 0).value}: " \
                     f"{self.declare_parameter('name', '').value}"
        os.makedirs(os.path.dirname(out), exist_ok=True)
        self.out, self.video, self.status = out, None, ''
        self.create_subscription(Image, '/spectator/image_raw', self.on_image, 1)
        self.create_subscription(String, '/scenario_status', lambda m: setattr(self, 'status', m.data),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_image(self, msg):
        if not self.status:  # nothing starts before the scenario says its first line
            return
        rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        img = cv2.cvtColor(rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3), cv2.COLOR_RGB2BGR)
        if self.video is None:
            self.video = cv2.VideoWriter(self.out, cv2.VideoWriter_fourcc(*'mp4v'), FPS,
                                         (msg.width, msg.height))
            self.get_logger().info(f'recording to {self.out}')
        cv2.rectangle(img, (0, 0), (msg.width, 92), (34, 36, 40), -1)
        cv2.putText(img, self.title, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.1, (50, 215, 255), 2, cv2.LINE_AA)
        cv2.putText(img, self.status, (20, 78), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (255, 255, 255), 1, cv2.LINE_AA)
        cv2.putText(img, 'simulation (Gazebo + ROS 2)', (msg.width - 330, msg.height - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1, cv2.LINE_AA)
        self.video.write(img)


def main():
    rclpy.init()
    node = Record3D()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node.video:
            node.video.release()  # without this the mp4 is unreadable


if __name__ == '__main__':
    main()
