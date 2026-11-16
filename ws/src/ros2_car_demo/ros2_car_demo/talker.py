import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class Talker(Node):
    def __init__(self):
        super().__init__('talker')
        self.declare_parameter('prefix', 'hello')
        self.pub = self.create_publisher(String, 'hello', 10)
        self.count = 0
        self.create_timer(1.0, self.tick)

    def tick(self):
        msg = String()
        msg.data = f'{self.get_parameter("prefix").value} {self.count}'
        self.count += 1
        self.get_logger().info(msg.data)
        self.pub.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(Talker())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
