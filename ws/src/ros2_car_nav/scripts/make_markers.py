#!/usr/bin/env python3
"""Draw ArUco markers 1..6 (DICT_4X4_50, like the old car) as PNG files.

Usage: make_markers.py [folder]   (default: the textures folder of models/markers)
"""
import os
import sys

import cv2

here = os.path.dirname(os.path.abspath(__file__))
out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
    here, '../../ros2_car_description/models/markers/materials/textures')
dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
for i in range(1, 7):
    # OpenCV 4.6 (the container) calls it drawMarker, 4.7+ generateImageMarker.
    draw = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
    cv2.imwrite(os.path.join(out, f'aruco_{i}.png'), draw(dictionary, i, 300))
print('wrote 6 markers to', out)
