"""Start the simulation, load the saved map and find the car on it.

Same arguments as sim.launch.py: gui:=false hides Gazebo, rviz:=false hides RViz.
The default world and map are the garage (steps 202b and 202c).
After it starts, click "2D Pose Estimate" in RViz and drag at the car's real
position and direction. Until you do, AMCL does not know where the car is.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory('ros2_car_bringup')
    amcl_params = os.path.join(bringup, 'config', 'amcl_params.yaml')
    map_yaml = PathJoinSubstitution([bringup, 'maps', [LaunchConfiguration('map'), '.yaml']])
    rviz_config = os.path.join(bringup, 'rviz', 'localization.rviz')
    sim_time = {'use_sim_time': True}

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='false = no Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='false = no RViz window'),
        DeclareLaunchArgument('world', default_value='garage',
                              description='world file name in worlds/, without .sdf'),
        DeclareLaunchArgument('x', default_value='0.0', description='car start x (m)'),
        DeclareLaunchArgument('y', default_value='0.0', description='car start y (m)'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='car start heading (rad)'),
        DeclareLaunchArgument('map', default_value='garage',
                              description='map file name in maps/, without .yaml; must match world'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'sim.launch.py')),
            launch_arguments={'world': LaunchConfiguration('world'),
                              'gui': LaunchConfiguration('gui'), 'rviz': 'false',
                              'x': LaunchConfiguration('x'), 'y': LaunchConfiguration('y'),
                              'yaw': LaunchConfiguration('yaw')}.items()),
        # map_server: reads the map .yaml/.pgm and publishes it on /map.
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=[amcl_params, sim_time, {'yaml_filename': map_yaml}]),
        # amcl: compares /scan with /map, publishes the map -> odom transform.
        Node(package='nav2_amcl', executable='amcl', name='amcl',
             parameters=[amcl_params, sim_time]),
        # Both nodes start "unconfigured". The lifecycle manager configures and
        # activates them in order (map first, then amcl).
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[sim_time, {'autostart': True,
                                    'node_names': ['map_server', 'amcl']}]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config],
             parameters=[sim_time],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
