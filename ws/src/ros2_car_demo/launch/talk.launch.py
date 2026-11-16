from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('prefix', default_value='hello'),
        Node(package='ros2_car_demo', executable='talker',
             parameters=[{'prefix': LaunchConfiguration('prefix')}]),
        Node(package='ros2_car_demo', executable='listener'),
    ])
