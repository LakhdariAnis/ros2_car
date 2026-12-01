#!/usr/bin/env python3
"""Show the scenario title in RViz, as text floating above the world.

Line 1 is fixed: "Scenario <number>: <name>". Line 2 is whatever the scenario
scripts publish on /scenario_status ("Going to station: dock", ...).
RViz layouts show the Marker display on /scenario_title.

Run (scenario.launch.py does this for you):
  ros2 run ros2_car_bringup scenario_title.py --ros-args -p number:=1 -p name:=Mapping
"""
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from visualization_msgs.msg import Marker

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class ScenarioTitle(Node):
    def __init__(self):
        super().__init__('scenario_title', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.title = f"Scenario {self.declare_parameter('number', 0).value}: " \
                     f"{self.declare_parameter('name', '').value}"
        # Above the top wall of the garage (y = +6), where the map is not drawn.
        self.x = self.declare_parameter('x', 0.0).value
        self.y = self.declare_parameter('y', 7.2).value
        self.status = ''
        self.pub = self.create_publisher(Marker, '/scenario_title', LATCHED)
        self.create_subscription(String, '/scenario_status', self.on_status, LATCHED)
        self.create_timer(1.0, self.draw)  # again every second, so a late RViz still gets it

    def on_status(self, msg):
        self.status = msg.data
        self.draw()

    def draw(self):
        for i, (text, size, dy, rgb) in enumerate([(self.title, 0.7, 0.0, (1.0, 0.85, 0.2)),
                                                    (self.status, 0.45, -0.8, (1.0, 1.0, 1.0))]):
            m = Marker()
            m.header.frame_id = 'map'
            m.ns, m.id, m.type, m.action = 'title', i, Marker.TEXT_VIEW_FACING, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = self.x, self.y + dy, 0.5
            m.pose.orientation.w = 1.0
            m.scale.z = size
            m.color.r, m.color.g, m.color.b = rgb
            m.color.a = 1.0
            m.text = text
            self.pub.publish(m)


def main():
    rclpy.init()
    try:
        rclpy.spin(ScenarioTitle())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
