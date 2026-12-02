#!/usr/bin/env python3
"""Move the film 'follow' camera: `back` metres behind and `up` metres above the car, smoothed.
The cameras in `track` stay at their spot and only turn toward the car (same smoothing).

Uses the car's true pose (/ground_truth) and Gazebo's set_pose service. Simulation only.
"""
import math

import rclpy
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_pb2 import Pose
from gz.transport13 import Node as GzNode
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter

TAU = 0.5  # seconds: how slowly the camera catches up, so it does not shake on turns
RATE = 30.0


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


class Follow(Node):
    def __init__(self):
        super().__init__('film_follow', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.back = self.declare_parameter('back', 2.2).value
        self.up = self.declare_parameter('up', 1.4).value
        self.pitch = self.declare_parameter('pitch', 0.42).value
        names = self.declare_parameter('track', [''] ).value
        xyz = self.declare_parameter('track_xyz', [0.0]).value
        self.track = {n: xyz[3 * i:3 * i + 3] for i, n in enumerate(names) if n}
        self.gz = GzNode()
        self.last = 0.0
        self.target = self.state = None  # (x, y, yaw)
        self.create_subscription(Odometry, '/ground_truth', self.on_truth, 10)

    def on_truth(self, m):
        # driven by the true pose itself (about one message per simulated frame), so no wall clock is involved
        p = m.pose.pose
        self.target = (p.position.x, p.position.y, yaw_of(p.orientation))
        now = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.state is None:
            self.state = list(self.target)
        elif now - self.last < 1.0 / RATE - 1e-6:
            return
        else:
            k = 1 - math.exp(-(now - self.last) / TAU)
            x, y, yaw = self.state
            dyaw = math.atan2(math.sin(self.target[2] - yaw), math.cos(self.target[2] - yaw))
            self.state = [x + k * (self.target[0] - x), y + k * (self.target[1] - y), yaw + k * dyaw]
        self.last = now
        x, y, yaw = self.state
        req = Pose()
        req.name = 'film_follow'
        req.position.x = x - self.back * math.cos(yaw)
        req.position.y = y - self.back * math.sin(yaw)
        req.position.z = self.up
        # yaw about z, then pitch about y (positive pitch looks down)
        cy, sy, cp, sp = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(self.pitch / 2), math.sin(self.pitch / 2)
        req.orientation.w, req.orientation.x = cy * cp, -sy * sp
        req.orientation.y, req.orientation.z = cy * sp, sy * cp
        ok = rep = True
        for name, (cx, cy, cz) in self.track.items():
            t = Pose()
            t.name, t.position.x, t.position.y, t.position.z = f'film_{name}', cx, cy, cz
            dx, dy, dz = x - cx, y - cy, 0.3 - cz  # look at the middle of the car
            tyaw, tpitch = math.atan2(dy, dx), math.atan2(-dz, math.hypot(dx, dy))
            cy_, sy_, cp_, sp_ = math.cos(tyaw / 2), math.sin(tyaw / 2), math.cos(tpitch / 2), math.sin(tpitch / 2)
            t.orientation.w, t.orientation.x, t.orientation.y, t.orientation.z = cy_ * cp_, -sy_ * sp_, cy_ * sp_, sy_ * cp_
            self.gz.request('/world/garage/set_pose', t, Pose, Boolean, 1000)
        ok, rep = self.gz.request('/world/garage/set_pose', req, Pose, Boolean, 1000)
        self.moves = getattr(self, 'moves', 0) + 1
        self.bad = getattr(self, 'bad', 0) + (0 if ok and rep.data else 1)
        if self.moves % 300 == 0:
            self.get_logger().info(f'follow: {self.moves} moves, {self.bad} failed, car at {x:.2f} {y:.2f} yaw {yaw:.2f}, camera at {req.position.x:.2f} {req.position.y:.2f} {req.position.z:.2f}')


def main():
    rclpy.init()
    node = Follow()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
