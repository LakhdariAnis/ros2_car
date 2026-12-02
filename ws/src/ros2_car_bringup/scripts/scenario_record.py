#!/usr/bin/env python3
"""Record a scenario to an mp4 without any window (headless).

Draws a top-down view from the ROS topics, a bit like the RViz layout: the map,
the lidar dots, AMCL's particle guesses, the Nav2 route, the car where the
software BELIEVES it is (slate blue) and, when the belief is wrong, a green
outline where the car REALLY is (from Gazebo's /ground_truth). The title and
the status line come from scenario_title.py / the scenario scripts.
This is not RViz or Gazebo itself, only a drawing made from the same topics.

  ros2 run ros2_car_bringup scenario_record.py --ros-args -p out:=/home/dev/ws/recordings/x.mp4
The file is finished when the node is stopped (Ctrl+C or the launch ends).
"""
import math
import os

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from nav2_msgs.msg import ParticleCloud
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformListener

W, H, FPS = 1280, 720, 10
SCALE = 48            # pixels per metre: 17 x 13 m of world fit under the title bar
X0, Y1 = -8.5, 6.5    # world x of the left edge, world y of the top edge of the picture
TOP = 90              # pixels kept for the title
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
BEST_EFFORT = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
BGR = dict(bg=(40, 36, 34), free=(250, 250, 250), unknown=(205, 205, 205), wall=(30, 30, 30),
           car=(150, 100, 60), truth=(60, 200, 60), scan=(40, 40, 230), cloud=(30, 120, 255),
           plan=(60, 190, 60), box=(220, 40, 200), graph=(200, 150, 0), title=(50, 215, 255), text=(255, 255, 255))


def w2p(x, y):
    """World metres to picture pixels."""
    return int(round((x - X0) * SCALE)), int(round(TOP + (Y1 - y) * SCALE))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


class Record(Node):
    def __init__(self):
        super().__init__('scenario_record', parameter_overrides=[Parameter('use_sim_time', value=True)])
        out = self.declare_parameter('out', '/home/dev/ws/recordings/scenario.mp4').value
        self.title = f"Scenario {self.declare_parameter('number', 0).value}: " \
                     f"{self.declare_parameter('name', '').value}"
        os.makedirs(os.path.dirname(out), exist_ok=True)
        self.video = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*'mp4v'), FPS, (W, H))
        self.layer = np.full((H, W, 3), BGR['bg'], np.uint8)  # the map, redrawn when /map changes
        self.status = ''
        self.saved = None  # latest /map as (grid, resolution, origin x, origin y)
        self.scan = self.cloud = self.plan = self.costmap = self.truth = None
        self.graph = {}  # slam_toolbox pose graph markers, by (namespace, id)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, LATCHED)
        self.create_subscription(OccupancyGrid, '/local_costmap/costmap', lambda m: setattr(self, 'costmap', m), LATCHED)
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), BEST_EFFORT)
        self.create_subscription(ParticleCloud, '/particle_cloud', lambda m: setattr(self, 'cloud', m), BEST_EFFORT)
        self.create_subscription(Path, '/plan', lambda m: setattr(self, 'plan', m), 1)
        self.create_subscription(Odometry, '/ground_truth', lambda m: setattr(self, 'truth', (
            m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))), 10)
        self.create_subscription(MarkerArray, '/slam_toolbox/graph_visualization', self.on_graph, 10)
        self.create_subscription(String, '/scenario_status', lambda m: setattr(self, 'status', m.data), LATCHED)
        self.create_timer(1.0 / FPS, self.frame)  # sim time: the video runs at simulation speed
        self.get_logger().info(f'recording to {out}')

    def on_map(self, m):
        img = np.full((m.info.height, m.info.width, 3), BGR['unknown'], np.uint8)
        d = np.array(m.data, np.int8).reshape(m.info.height, m.info.width)
        img[d == 0], img[d >= 50] = BGR['free'], BGR['wall']
        res = m.info.resolution
        self.saved = (d, res, m.info.origin.position.x, m.info.origin.position.y)
        size = (max(1, round(m.info.width * res * SCALE)), max(1, round(m.info.height * res * SCALE)))
        img = cv2.resize(img[::-1], size, interpolation=cv2.INTER_NEAREST)  # row 0 of a map is the south
        px, py = w2p(m.info.origin.position.x, m.info.origin.position.y + m.info.height * res)
        layer = np.full((H, W, 3), BGR['bg'], np.uint8)
        x0, y0, x1, y1 = max(px, 0), max(py, TOP), min(px + size[0], W), min(py + size[1], H)
        if x1 > x0 and y1 > y0:
            layer[y0:y1, x0:x1] = img[y0 - py:y1 - py, x0 - px:x1 - px]
        self.layer = layer

    def on_graph(self, msg):
        for m in msg.markers:
            if m.action == Marker.DELETEALL:
                self.graph.clear()
            elif m.action == Marker.DELETE:
                self.graph.pop((m.ns, m.id), None)
            else:
                self.graph[(m.ns, m.id)] = m

    def belief(self):
        try:
            t = self.tf.lookup_transform('map', 'base_link', Time()).transform
            return t.translation.x, t.translation.y, yaw_of(t.rotation)
        except Exception:
            return None

    def car(self, img, pose, colour, thick):
        x, y, a = pose
        c, s = math.cos(a), math.sin(a)
        pts = [(x + c * u - s * v, y + s * u + c * v)
               for u, v in ((0.35, 0.25), (0.35, -0.25), (-0.35, -0.25), (-0.35, 0.25))]
        cv2.polylines(img, [np.array([w2p(*p) for p in pts], np.int32)], True, colour, thick, cv2.LINE_AA)
        cv2.line(img, w2p(x, y), w2p(x + 0.6 * c, y + 0.6 * s), colour, thick, cv2.LINE_AA)

    def frame(self):
        if not self.status:  # nothing starts before the scenario says its first line
            return
        img = self.layer.copy()
        if self.costmap is not None and self.saved is not None:
            # A new obstacle: lethal cell (100) of the local costmap where the saved map said "free".
            m, (grid, res, ox, oy) = self.costmap, self.saved
            d = np.array(m.data, np.int8).reshape(m.info.height, m.info.width)
            for j, i in zip(*np.nonzero(d == 100)):
                x = m.info.origin.position.x + (i + 0.5) * m.info.resolution
                y = m.info.origin.position.y + (j + 0.5) * m.info.resolution
                gi, gj = int((x - ox) / res), int((y - oy) / res)
                if 0 <= gj < grid.shape[0] and 0 <= gi < grid.shape[1] and grid[gj, gi] == 0:
                    cv2.circle(img, w2p(x, y), 2, BGR['box'], -1)
        pose = self.belief()
        # Pose graph: a line per edge (measured move), a dot per node (saved car pose).
        for m in self.graph.values():
            if m.type == Marker.LINE_LIST:
                for a, b in zip(m.points[::2], m.points[1::2]):
                    cv2.line(img, w2p(a.x, a.y), w2p(b.x, b.y), BGR['graph'], 1, cv2.LINE_AA)
            else:
                cv2.circle(img, w2p(m.pose.position.x, m.pose.position.y), 3, BGR['graph'], -1)
        if self.plan is not None and self.plan.poses:
            pts = np.array([w2p(p.pose.position.x, p.pose.position.y) for p in self.plan.poses], np.int32)
            cv2.polylines(img, [pts], False, BGR['plan'], 2, cv2.LINE_AA)
        if self.cloud is not None:
            for p in self.cloud.particles[::3]:
                cv2.circle(img, w2p(p.pose.position.x, p.pose.position.y), 2, BGR['cloud'], -1)
        if pose and self.scan is not None:  # drawn where the belief says, like RViz does
            s = self.scan
            for k, r in enumerate(s.ranges[::4]):
                if s.range_min < r < s.range_max:
                    a = pose[2] + s.angle_min + k * 4 * s.angle_increment
                    cv2.circle(img, w2p(pose[0] + r * math.cos(a), pose[1] + r * math.sin(a)), 1, BGR['scan'], -1)
        if self.truth and pose and math.dist(self.truth[:2], pose[:2]) > 0.3:
            self.car(img, self.truth, BGR['truth'], 2)  # the car is really here, not where it thinks
            cv2.putText(img, 'real position', (w2p(*self.truth[:2])[0] + 14, w2p(*self.truth[:2])[1]),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, BGR['truth'], 1, cv2.LINE_AA)
        if pose or self.truth:
            self.car(img, pose or self.truth, BGR['car'], 3)
        cv2.putText(img, self.title, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.1, BGR['title'], 2, cv2.LINE_AA)
        cv2.putText(img, self.status, (20, 78), cv2.FONT_HERSHEY_SIMPLEX, 0.75, BGR['text'], 1, cv2.LINE_AA)
        for k, (colour, text) in enumerate([
                (BGR['car'], 'blue car: where the car thinks it is'),
                (BGR['truth'], 'green car: where it really is (only if different)'),
                (BGR['scan'], 'red dots: what the lidar sees'),
                (BGR['cloud'], 'orange dots: AMCL guesses (particles)'),
                (BGR['plan'], 'green line: route from Nav2'),
                (BGR['box'], 'magenta dots: new obstacle'),
                (BGR['graph'], 'teal dots and lines: SLAM pose graph')]):
            cv2.circle(img, (845, TOP + 30 + 34 * k), 7, colour, -1)
            cv2.putText(img, text, (865, TOP + 36 + 34 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        BGR['text'], 1, cv2.LINE_AA)
        cv2.putText(img, 'simulation (Gazebo + ROS 2)', (W - 330, H - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (160, 160, 160), 1, cv2.LINE_AA)
        self.video.write(img)


def main():
    rclpy.init()
    node = Record()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.video.release()  # without this the mp4 is unreadable


if __name__ == '__main__':
    main()
