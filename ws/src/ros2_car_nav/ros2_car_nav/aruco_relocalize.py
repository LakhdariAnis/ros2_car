"""Correct where the car thinks it is when the camera sees a known ArUco marker.

Simulation only. The old car did the same with ORB-SLAM3: when tracking was
lost, a marker's known spot gave the camera's true pose, injected with
InjectPoseHint. Here the tool is different: the pose goes to /initialpose,
and AMCL restarts its guesses around it.

The chain, for each camera picture:
  1. detect: find the marker's 4 corners and its id (DICT_4X4_50)
  2. solvePnP: from the corners and the real marker size, where the marker
     is seen from the camera (distance and angle)
  3. flip it around: markers.yaml says where the marker hangs on the map, so
     the camera is "that far in front of it". The transform tree says where
     the camera sits on the car, so we get the car's map pose.
  4. publish it on /initialpose, but only for a close, clear marker, and at
     most once every min_interval seconds. Then ask AMCL a few times to
     compare the lidar with the map without moving, which sharpens the
     marker's rough pose (about 15 cm and 8 degrees seen head-on). A wrong correction throws AMCL's
     good guesses away and puts it somewhere wrong with full confidence,
     which is worse than no correction at all.

Run: ros2 run ros2_car_nav aruco_relocalize
     ros2 run ros2_car_nav aruco_relocalize --ros-args -p max_distance:=2.0
"""
import math
import os

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformListener

# camera_link points x forward, y left, z up. OpenCV's camera points z forward,
# x right, y down. Columns: OpenCV's x, y, z axes written in camera_link.
LINK_FROM_OPENCV = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)


def pose_matrix(rotation, position):
    """4x4 pose: a rotation and a position in one matrix, so poses chain by @."""
    m = np.eye(4)
    m[:3, :3], m[:3, 3] = rotation, position
    return m


def quat_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tf_to_matrix(t):
    p = t.transform.translation
    return pose_matrix(quat_to_matrix(t.transform.rotation), [p.x, p.y, p.z])


def marker_on_map(x, y, z, yaw):
    """Map pose of a marker on a wall, in solvePnP's marker axes:
    z out of the marker (the way it faces), y up, x to the right as you look at it."""
    out = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    up = np.array([0.0, 0.0, 1.0])
    return pose_matrix(np.column_stack([np.cross(up, out), up, out]), [x, y, z])


def load_markers(path):
    with open(path) as f:
        data = yaml.safe_load(f)
    markers = {int(i): marker_on_map(m['x'], m['y'], data['z'], m['yaw'])
               for i, m in data['markers'].items()}
    return markers, float(data['size'])


class ArucoRelocalize(Node):
    def __init__(self):
        super().__init__('aruco_relocalize',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        default_file = os.path.join(get_package_share_directory('ros2_car_nav'),
                                    'config', 'markers.yaml')
        path = self.declare_parameter('markers_file', default_file).value
        # Limits on which markers we trust. Step 207 saw markers up to about 4 m,
        # but far away a pixel of error is many cm on the map.
        self.max_distance = self.declare_parameter('max_distance', 1.5).value  # m
        self.max_angle = math.radians(self.declare_parameter('max_angle', 45.0).value)  # deg
        self.min_interval = self.declare_parameter('min_interval', 5.0).value  # s
        # If AMCL is already this close to the marker's answer, leave it alone.
        self.agree_distance = self.declare_parameter('agree_distance', 0.3).value  # m
        self.agree_angle = math.radians(self.declare_parameter('agree_angle', 15.0).value)  # deg

        self.markers, size = load_markers(path)
        h = size / 2
        # Marker corners in the marker's own axes, in the order detect returns
        # them: top-left, top-right, bottom-right, bottom-left.
        self.corners_3d = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]])
        self.camera_matrix = self.distortion = None
        self.last_fix = None

        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.nomotion = self.create_client(Empty, '/request_nomotion_update')
        self.polish_left = 0
        self.create_timer(0.3, self.polish)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 1)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, 1)
        self.get_logger().info(f'{len(self.markers)} markers loaded from {path}. '
                               f'Waiting for markers closer than {self.max_distance} m.')

    def polish(self):
        # AMCL only checks the lidar after the car moves. This asks it to check
        # now, once per call, so the walls pull the marker's pose into place.
        if self.polish_left and self.nomotion.service_is_ready():
            self.nomotion.call_async(Empty.Request())
            self.polish_left -= 1

    def on_info(self, msg):
        self.camera_matrix = np.array(msg.k, float).reshape(3, 3)
        self.distortion = np.array(msg.d, float)

    def detect(self, msg):
        # The bridge gives R8G8B8: 3 bytes per pixel. Rows may be padded (step).
        rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        gray = cv2.cvtColor(rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3),
                            cv2.COLOR_RGB2GRAY)
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        if hasattr(cv2.aruco, 'ArucoDetector'):  # OpenCV 4.7+
            corners, ids, _ = cv2.aruco.ArucoDetector(dictionary).detectMarkers(gray)
        else:  # OpenCV 4.6 (the container)
            corners, ids, _ = cv2.aruco.detectMarkers(gray, dictionary)
        return [] if ids is None else list(zip(ids.flatten(), corners))

    def on_image(self, msg):
        stamp = Time.from_msg(msg.header.stamp)
        if self.camera_matrix is None:
            return
        if self.last_fix and (stamp - self.last_fix).nanoseconds < self.min_interval * 1e9:
            return
        log = self.get_logger()
        for marker_id, corners in self.detect(msg):
            marker_id = int(marker_id)
            if marker_id not in self.markers:
                log.warn(f'marker {marker_id} is not in markers.yaml, ignored',
                         throttle_duration_sec=2.0)
                continue
            ok, rvec, tvec = cv2.solvePnP(self.corners_3d, corners[0].astype(float),
                                          self.camera_matrix, self.distortion,
                                          flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok:
                continue
            camera_to_marker = pose_matrix(cv2.Rodrigues(rvec)[0], tvec.flatten())
            distance = float(np.linalg.norm(tvec))
            # Angle between the marker's face and the line to the camera: 0 = head-on.
            angle = math.acos(min(1.0, -camera_to_marker[:3, 2] @ tvec.flatten() / distance))
            if distance > self.max_distance:
                log.info(f'marker {marker_id} at {distance:.2f} m is farther than '
                         f'{self.max_distance} m, ignored', throttle_duration_sec=2.0)
                continue
            if angle > self.max_angle:
                log.info(f'marker {marker_id} seen at {math.degrees(angle):.0f} deg, more than '
                         f'{math.degrees(self.max_angle):.0f}, ignored', throttle_duration_sec=2.0)
                continue
            try:
                base_to_link = tf_to_matrix(self.tf.lookup_transform(
                    'base_link', msg.header.frame_id or 'camera_link', Time()))
            except Exception as e:  # tf2 raises several kinds; all mean "not yet"
                log.warn(f'no camera transform yet: {e}', throttle_duration_sec=2.0)
                return
            base_to_camera = base_to_link @ pose_matrix(LINK_FROM_OPENCV, [0, 0, 0])
            # map->car = map->marker, then marker->camera, then camera->car.
            map_to_base = (self.markers[marker_id] @ np.linalg.inv(camera_to_marker)
                           @ np.linalg.inv(base_to_camera))
            belief = self.belief(msg.header.stamp)
            if belief is None:
                log.warn('waiting for AMCL to publish map -> base_link', throttle_duration_sec=2.0)
                return
            self.publish(msg.header.stamp, map_to_base, marker_id, distance, belief)
            self.last_fix = stamp
            return

    def belief(self, stamp):
        """Where AMCL thinks the car was when the picture was taken: x, y, yaw."""
        for when in (Time.from_msg(stamp), Time()):  # then the latest, if too new
            try:
                t = self.tf.lookup_transform('map', 'base_link', when).transform
                q = t.rotation
                return (t.translation.x, t.translation.y,
                        math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))
            except Exception:
                pass
        return None

    def publish(self, stamp, pose, marker_id, distance, belief):
        x, y = pose[0, 3], pose[1, 3]
        yaw = math.atan2(pose[1, 0], pose[0, 0])
        seen = (f'marker {marker_id} at {distance:.2f} m: car at x {x:.2f}, y {y:.2f}, '
                f'yaw {math.degrees(yaw):.0f} deg')
        jump = math.hypot(x - belief[0], y - belief[1])
        turn = abs(math.remainder(yaw - belief[2], 2 * math.pi))
        # Close enough: AMCL's lidar pose is sharper than the marker's, keep it.
        if jump < self.agree_distance and turn < self.agree_angle:
            self.get_logger().info(f'{seen}, AMCL agrees ({jump:.2f} m off), no correction')
            return
        seen += f', corrected by {jump:.2f} m and {math.degrees(turn):.0f} deg'
        out = PoseWithCovarianceStamped()
        # The picture's time: AMCL adds the odometry moved since then.
        out.header.stamp, out.header.frame_id = stamp, 'map'
        p = out.pose.pose
        p.position.x, p.position.y = x, y
        p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        # How sure we are, as standard deviations squared: 15 cm and 8 degrees,
        # measured head-on at 1 to 1.5 m. AMCL spreads its new guesses this wide,
        # so the lidar can then pick the best ones.
        out.pose.covariance[0] = out.pose.covariance[7] = 0.15 ** 2
        out.pose.covariance[35] = math.radians(8) ** 2
        self.pub.publish(out)
        self.polish_left = 20
        self.get_logger().info(seen)


def main():
    rclpy.init()
    node = ArucoRelocalize()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():  # a real error; otherwise it is only the shutdown racing spin
            raise


if __name__ == '__main__':
    main()
