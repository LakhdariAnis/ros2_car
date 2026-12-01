"""One command per talk scenario: Gazebo, RViz, the car in the right place, a title, and the show.

  ros2 launch ros2_car_bringup scenario.launch.py scenario:=map
Scenarios (all simulation):
  map         1  mapping: the car drives the loop by itself and the map grows
  station     2  navigation: the car visits each station in turn
  obstacle    3  like 2, and a box falls in the aisle while the car drives
  lost        4  the car starts lost in a look-alike bay and finds itself by turning
  lost_aruco  5  same start, but a marker on the wall puts it right at once
record:=true also writes a video, ws/recordings/<scenario>.mp4.
video3d:=true also writes the Gazebo 3D view, ws/recordings/<scenario>_3d.mp4.
check:=true runs headless (no windows), prints PASS or FAIL and stops by itself.
"""
import os
import sys

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# name -> (number, title, launch file of the stack)
SCENARIOS = {
    'map': (1, 'Build the map live', 'mapping'),
    'station': (2, 'Go to a station', 'nav'),
    'obstacle': (3, 'Surprise obstacle', 'nav'),
    'lost': (4, 'Lost and found', 'localization'),
    'lost_aruco': (5, 'Lost and found with an ArUco marker', 'localization'),
}


def build(context):
    name = LaunchConfiguration('scenario').perform(context)
    if name not in SCENARIOS:
        sys.exit(f"Unknown scenario '{name}'. Valid scenarios: {', '.join(SCENARIOS)}")
    number, title, stack = SCENARIOS[name]
    check = LaunchConfiguration('check').perform(context) == 'true'
    gui = 'false' if check else LaunchConfiguration('gui').perform(context)
    rviz = 'false' if check else LaunchConfiguration('rviz').perform(context)
    bringup = get_package_share_directory('ros2_car_bringup')
    with open(os.path.join(get_package_share_directory('ros2_car_description'),
                           'worlds', 'garage.yaml')) as f:
        facts = yaml.safe_load(f)

    args = {'gui': gui, 'rviz': rviz}
    director = ('go_to_station.py', [])
    delay = 0.0
    extra = []
    if name == 'map':
        director, delay = ('scenario_map.py', []), 15.0  # let slam_toolbox start first
    elif name == 'station':
        director = ('go_to_station.py', ['bench', 'printers', 'dock', 'desk'])
    elif name == 'obstacle':
        director = ('go_to_station.py', ['dock', 'desk', '--box-on', 'desk'])
    else:
        bay = facts['lookalike']['bay_2']
        args.update(x=str(bay['x']), y=str(bay['y']), yaw=str(bay['yaw']))
        director = ('scenario_lost.py', ['--aruco'] if name == 'lost_aruco' else [])

    run = Node(package='ros2_car_bringup', executable=director[0], arguments=director[1],
               output='screen')
    if LaunchConfiguration('record').perform(context) == 'true':
        # Headless video of the scenario, drawn from the topics (see scenario_record.py).
        extra.append(Node(package='ros2_car_bringup', executable='scenario_record.py',
                          parameters=[{'number': number, 'name': title,
                                       'out': f'/home/dev/ws/recordings/{name}.mp4'}]))
    if LaunchConfiguration('video3d').perform(context) == 'true':
        # Gazebo's own 3D picture from a camera high above the garage (config/spectator.sdf).
        extra += [
            Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-world', 'garage', '-file', os.path.join(bringup, 'config', 'spectator.sdf'),
                            # create overrides the pose in the file, so the pose is given here
                            '-x', '0', '-y', '-10', '-z', '12', '-R', '0', '-P', '0.876', '-Y', '1.5708']),
            Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                 arguments=['/spectator/image_raw@sensor_msgs/msg/Image[gz.msgs.Image']),
            Node(package='ros2_car_bringup', executable='scenario_record_3d.py',
                 parameters=[{'number': number, 'name': title,
                              'out': f'/home/dev/ws/recordings/{name}_3d.mp4'}]),
        ]
    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', f'{stack}.launch.py')),
            launch_arguments=args.items()),
        Node(package='ros2_car_bringup', executable='scenario_title.py',
             parameters=[{'number': number, 'name': title}]),
        *extra,
        TimerAction(period=delay, actions=[run]) if delay else run,
    ]
    if check:
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=run, on_exit=[EmitEvent(event=Shutdown(reason='scenario check finished'))])))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scenario', description=f"one of: {', '.join(SCENARIOS)}"),
        DeclareLaunchArgument('check', default_value='false',
                              description='true = headless, print PASS or FAIL, then stop'),
        DeclareLaunchArgument('record', default_value='false',
                              description='true = also write ws/recordings/<scenario>.mp4'),
        DeclareLaunchArgument('video3d', default_value='false',
                              description='true = also write ws/recordings/<scenario>_3d.mp4 from a Gazebo camera'),
        DeclareLaunchArgument('gui', default_value='true', description='false = no Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true', description='false = no RViz window'),
        OpaqueFunction(function=build),
    ])
