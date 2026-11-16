"""Start Gazebo with the room and put the car in it. gui:=false runs without a window."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    world = os.path.join(get_package_share_directory('ros2_car_description'),
                         'worlds', 'room.sdf')
    model = os.path.join(get_package_share_directory('ros2_car_description'),
                         'urdf', 'ros2_car.urdf.xacro')
    robot_description = ParameterValue(Command(['xacro ', model]), value_type=str)
    gui = LaunchConfiguration('gui')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='false = no Gazebo window'),
        # -r starts the simulation running. With the window, one program does both
        # jobs; with gui:=false, -s runs only the simulation "server".
        ExecuteProcess(cmd=['gz', 'sim', '-r', world], output='screen',
                       condition=IfCondition(gui)),
        ExecuteProcess(cmd=['gz', 'sim', '-r', '-s', world], output='screen',
                       condition=UnlessCondition(gui)),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description,
                          'use_sim_time': True}]),
        # Reads the model from /robot_description and spawns it in world "room".
        # z = 0.1 drops it a few cm so it settles on the floor.
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-world', 'room', '-name', 'ros2_car',
                        '-topic', 'robot_description', '-z', '0.1']),
    ])
