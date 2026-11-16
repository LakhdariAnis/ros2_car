"""Show the car model in RViz, with sliders to turn each wheel."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command


def generate_launch_description():
    model = os.path.join(get_package_share_directory('ros2_car_description'),
                         'urdf', 'ros2_car.urdf.xacro')
    rviz_config = os.path.join(get_package_share_directory('ros2_car_bringup'),
                               'rviz', 'view_model.rviz')
    # xacro expands the model file into plain URDF text at launch time.
    robot_description = ParameterValue(Command(['xacro ', model]), value_type=str)

    return LaunchDescription([
        # Reads the model and publishes where every link is (the TF tree).
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        # Small window with one slider per wheel joint.
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config]),
    ])
