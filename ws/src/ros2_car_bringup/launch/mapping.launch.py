"""Start the simulation and draw a map of the world live while you drive.

Same arguments as sim.launch.py: gui:=false hides Gazebo, rviz:=false hides RViz
(here RViz is on by default, because the map is the point).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory('ros2_car_bringup')
    slam_params = os.path.join(bringup, 'config', 'slam_params.yaml')
    rviz_config = os.path.join(bringup, 'rviz', 'mapping.rviz')

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='garage',
                              description='world file name in worlds/, without .sdf'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='false = no Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='false = no RViz window'),
        DeclareLaunchArgument('imu_drift', default_value='0',
                              description='fake gyro drift in deg/s, to show a loop closure (0 = off)'),
        # Gazebo, the car, the bridge. rviz stays off here; this file opens its
        # own RViz with the map layout.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'sim.launch.py')),
            launch_arguments={'world': LaunchConfiguration('world'),
                              'gui': LaunchConfiguration('gui'), 'rviz': 'false',
                              'imu_drift': LaunchConfiguration('imu_drift')}.items()),
        # slam_toolbox: reads /scan and odom -> base_link, publishes /map and
        # the map -> odom correction. "async" = it may skip scans when busy,
        # so the car never waits for the mapper. Its own launch file is used
        # because the node must be "configured" and "activated" after start,
        # and that file already does both.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
            launch_arguments={'slam_params_file': slam_params, 'use_sim_time': 'true'}.items()),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
