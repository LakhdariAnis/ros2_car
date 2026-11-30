#!/usr/bin/env python3
"""Print the ArUco ids (DICT_4X4_50) that the car's camera sees right now.

Usage: see_markers.py [--watch]
One line per marker: id and its side in pixels (smaller = farther away).
No marker in view prints "no marker". --watch repeats for every image.
"""
import sys

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


class SeeMarkers(Node):
    def __init__(self, watch):
        super().__init__('see_markers', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.watch = watch
        self.detector = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),
            cv2.aruco.DetectorParameters()) if hasattr(cv2.aruco, 'ArucoDetector') else None
        self.create_subscription(Image, '/camera/image_raw', self.on_image, 1)

    def on_image(self, msg):
        # The bridge gives R8G8B8: 3 bytes per pixel. Rows may be padded (step).
        rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        gray = cv2.cvtColor(rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3),
                            cv2.COLOR_RGB2GRAY)
        if self.detector:
            corners, ids, _ = self.detector.detectMarkers(gray)
        else:  # OpenCV 4.6 (the container)
            corners, ids, _ = cv2.aruco.detectMarkers(
                gray, cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
        if ids is None:
            print('no marker', flush=True)
        else:
            for c, i in sorted(zip(corners, ids.flatten()), key=lambda t: t[1]):
                print(f'id {i}  side {np.linalg.norm(c[0][0] - c[0][1]):.0f} px', flush=True)
        if not self.watch:
            raise SystemExit


def main():
    rclpy.init()
    node = SeeMarkers('--watch' in sys.argv)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass


if __name__ == '__main__':
    main()
