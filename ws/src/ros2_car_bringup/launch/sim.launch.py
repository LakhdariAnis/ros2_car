"""Start Gazebo with a world and put the car in it. gui:=false runs without a window.

world:=room opens the old room; the default is the garage.
x:=, y:=, yaw:= set where the car starts (default: the world origin).
imu_drift:=0.3 adds a fake gyro drift in deg/s (talk only, default 0 = off).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    world_name = LaunchConfiguration('world')
    world = PathJoinSubstitution([get_package_share_directory('ros2_car_description'),
                                  'worlds', [world_name, '.sdf']])
    model = os.path.join(get_package_share_directory('ros2_car_description'),
                         'urdf', 'ros2_car.urdf.xacro')
    robot_description = ParameterValue(Command(['xacro ', model]), value_type=str)
    bridge = os.path.join(get_package_share_directory('ros2_car_bringup'),
                          'config', 'bridge.yaml')
    rviz_config = os.path.join(get_package_share_directory('ros2_car_bringup'),
                               'rviz', 'sim.rviz')
    ekf = os.path.join(get_package_share_directory('ros2_car_bringup'),
                       'config', 'ekf.yaml')
    gui = LaunchConfiguration('gui')
    drift = LaunchConfiguration('imu_drift')

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='garage',
                              description='world file name in worlds/, without .sdf'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='false = no Gazebo window'),
        DeclareLaunchArgument('x', default_value='0.0', description='car start x in the world (m)'),
        DeclareLaunchArgument('y', default_value='0.0', description='car start y in the world (m)'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='car start heading (rad)'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='true = also open RViz with the sensor view'),
        DeclareLaunchArgument('imu_drift', default_value='0',
                              description='fake gyro drift in deg/s for the talk (0 = off)'),
        # -r starts the simulation running; -s runs only the simulation "server".
        ExecuteProcess(cmd=['gz', 'sim', '-r', '-s', world], output='screen'),
        # The window (-g) is a separate program, so if it crashes the simulation
        # keeps running.
        ExecuteProcess(cmd=['gz', 'sim', '-g'],
                       output='screen', condition=IfCondition(gui)),
        # Gazebo and ROS 2 speak different languages (gz.msgs vs ROS messages).
        # The bridge translates, one topic per line of bridge.yaml.
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': bridge, 'use_sim_time': True}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description,
                          # Use Gazebo's clock (/clock), not the wall clock,
                          # so every node agrees on "now" even when the
                          # simulation runs slower or is paused.
                          'use_sim_time': True}]),
        # Reads the model from /robot_description and spawns it in the world.
        # The world name inside the .sdf must match its file name.
        # z = 0.075 drops it 1.5 cm so it settles on the floor (base_link is
        # 0.059 m above the wheel bottoms).
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-world', world_name, '-name', 'ros2_car',
                        '-topic', 'robot_description', '-z', '0.075',
                        '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                        '-Y', LaunchConfiguration('yaw')]),
        # EKF: blends wheels (/odom) and IMU into /odometry/filtered and the
        # odom -> base_link transform. See config/ekf.yaml.
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             output='screen', parameters=[ekf, {'imu0': PythonExpression(
                 ["'/imu/data_drift' if ", drift, " != 0 else '/imu/data'"])}]),
        # Only for the talk: a gyro that drifts, so a loop closure has something to fix.
        Node(package='ros2_car_bringup', executable='imu_drift.py',
             parameters=[{'deg_per_s': PythonExpression(['float(', drift, ')']), 'use_sim_time': True}],
             condition=IfCondition(PythonExpression([drift, ' != 0']))),
        # RViz shows what ROS 2 receives: lidar dots, camera picture, the car.
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config],
             parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
