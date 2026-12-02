#!/usr/bin/env python3
"""Record every Gazebo film camera of one scenario to a clean 1080p mp4 (no text), simulation only.

One node for all cameras. Starts at the first /scenario_status line and runs on simulation time:
a frame is kept only when its stamp is at least 1/30 s after the last kept one, so the video plays
at real speed whatever the real-time factor was. Writes <out>/<camera>.mp4 (OpenCV avc1) and
<out>/frames.txt with the frame check. With stills:=true it saves <out>/stills/<camera>.jpg
after still_after simulation seconds and stops.
"""
import os
import queue
import threading

import cv2
import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

FPS = 30


class Writer(threading.Thread):
    """Encodes in its own thread, so a slow encoder does not make ROS drop frames."""

    def __init__(self, path):
        super().__init__(daemon=True)
        self.path, self.q, self.video = path, queue.Queue(maxsize=90), None
        self.start()

    def run(self):
        while (img := self.q.get()) is not None:
            if self.video is None:
                self.video = cv2.VideoWriter(self.path, cv2.VideoWriter_fourcc(*'avc1'), FPS,
                                             (img.shape[1], img.shape[0]))
            self.video.write(img)
        if self.video:
            self.video.release()  # without this the mp4 is unreadable


class FilmRecorder(Node):
    def __init__(self):
        super().__init__('film_recorder', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.out = self.declare_parameter('out', '/home/dev/ws/recordings/film/x').value
        self.cams = self.declare_parameter('cameras', ['follow']).value
        self.stills = self.declare_parameter('stills', False).value
        os.makedirs(os.path.join(self.out, 'stills' if self.stills else '.'), exist_ok=True)
        self.still_after = self.declare_parameter('still_after', 6.0).value  # sim seconds after the first status line
        self.started = self.stop = False
        self.first = {c: None for c in self.cams}   # stamp of the first kept frame
        self.last = {c: None for c in self.cams}    # stamp of the last kept frame
        self.count = {c: 0 for c in self.cams}
        self.done = set()
        self.writers = {} if self.stills else {c: Writer(f'{self.out}/{c}.mp4') for c in self.cams}
        self.create_subscription(String, '/scenario_status', self.on_status,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        qos = QoSProfile(depth=60, reliability=ReliabilityPolicy.RELIABLE)  # deep: never drop a frame
        for c in self.cams:
            self.create_subscription(Image, f'/film/{c}/image_raw', lambda m, c=c: self.on_image(c, m), qos)

    def on_status(self, _):
        self.started = True

    def on_image(self, cam, msg):
        if not self.started:
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.first[cam] is None:
            self.first[cam] = t
        elif t - self.first[cam] < self.still_after and self.stills:
            return
        if self.stills:
            if cam in self.done:
                return
            cv2.imwrite(f'{self.out}/stills/{cam}.jpg', self.to_bgr(msg))
            self.done.add(cam)
            self.get_logger().info(f'still {cam}')
            if len(self.done) == len(self.cams):
                self.stop = True  # main() stops the node; the launch then shuts the rest down
            return
        if self.last[cam] is not None and t - self.last[cam] < 0.9 / FPS:
            return
        self.last[cam] = t
        self.count[cam] += 1
        self.writers[cam].q.put(self.to_bgr(msg))

    @staticmethod
    def to_bgr(msg):
        rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        return cv2.cvtColor(rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3), cv2.COLOR_RGB2BGR)

    def finish(self):
        for w in self.writers.values():
            w.q.put(None)
        for w in self.writers.values():
            w.join()
        if self.stills:
            return
        # frame check: frames kept against simulation seconds x 30 (stamps first to last frame)
        with open(f'{self.out}/frames.txt', 'w') as f:
            for c in self.cams:
                secs = (self.last[c] - self.first[c]) if self.count[c] > 1 else 0.0
                want = secs * FPS + 1
                f.write(f'{c} {self.count[c]} {want:.1f} {secs:.2f}\n')


def main():
    rclpy.init()
    node = FilmRecorder()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        while rclpy.ok() and not node.stop:
            ex.spin_once(timeout_sec=0.2)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.finish()


if __name__ == '__main__':
    main()
