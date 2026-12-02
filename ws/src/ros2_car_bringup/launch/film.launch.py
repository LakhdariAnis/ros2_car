"""Film one scenario with its cameras, headless (simulation only).

  ros2 launch ros2_car_bringup film.launch.py scenario:=station
  ros2 launch ros2_car_bringup film.launch.py scenario:=station stills:=true
Runs scenario.launch.py with check:=true, spawns the cameras that config/film_cameras.yaml lists
for the scenario, bridges /film/<camera>/image_raw and starts film_recorder.py (clean mp4 per
camera in ws/recordings/film/<scenario>/) and film_follow.py (moves the follow camera).
stills:=true saves one JPEG per camera instead and stops. rtf slows Gazebo down (1.0 = real time).
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

OUT = '/home/dev/ws/recordings/film'


def build(context):
    name = LaunchConfiguration('scenario').perform(context)
    stills = LaunchConfiguration('stills').perform(context) == 'true'
    rtf = LaunchConfiguration('rtf').perform(context)
    bringup = get_package_share_directory('ros2_car_bringup')
    with open(os.path.join(bringup, 'config', 'film_cameras.yaml')) as f:
        plan = yaml.safe_load(f)
    names = plan['scenarios'][name]
    gz_cams = [c for c in names if c != 'map']
    with open(os.path.join(bringup, 'config', 'film_camera.sdf')) as f:
        template = f.read()
    out = f'{OUT}/{name}'
    os.makedirs(out, exist_ok=True)

    spawn, bridge = [], []
    for cam in gz_cams:
        c = plan['cameras'][cam]
        sdf = f'/tmp/film_{cam}.sdf'
        with open(sdf, 'w') as f:
            f.write(template.replace('@NAME@', cam).replace('@FOV@', str(c['fov'])))
        # follow starts anywhere; film_follow.py moves it. The pose goes to create (it ignores the file's).
        p = c if cam != 'follow' else dict(x=0.0, y=0.0, z=2.0, roll=0.0, pitch=0.42, yaw=0.0)
        spawn.append(Node(package='ros_gz_sim', executable='create', output='screen',
                          arguments=['-world', 'garage', '-file', sdf, '-name', f'film_{cam}',
                                     '-x', str(p['x']), '-y', str(p['y']), '-z', str(p['z']),
                                     '-R', str(p['roll']), '-P', str(p['pitch']), '-Y', str(p['yaw'])]))
        bridge.append(f'/film/{cam}/image_raw@sensor_msgs/msg/Image[gz.msgs.Image')

    from_scenario = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'scenario.launch.py')),
        launch_arguments={'scenario': name, 'check': 'true'}.items())
    recorder = Node(package='ros2_car_bringup', executable='film_recorder.py', output='screen',
                    parameters=[{'out': out, 'cameras': gz_cams, 'stills': stills,
                                 # the lost scenarios are short; the others need time to start driving
                                 'still_after': 8.0 if name.startswith('lost') else 25.0}])
    actions = [
        from_scenario, *spawn,
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen', arguments=bridge),
        recorder,
    ]
    if rtf != '1.0':  # slow Gazebo down when the recorder loses frames (film_record.sh passes rtf)
        actions.append(TimerAction(period=3.0, actions=[ExecuteProcess(cmd=[
            'gz', 'service', '-s', '/world/garage/set_physics', '--reqtype', 'gz.msgs.Physics',
            '--reptype', 'gz.msgs.Boolean', '--timeout', '5000',
            '--req', f'real_time_factor: {rtf}'], output='screen')]))
    if 'follow' in gz_cams:
        f = plan['cameras']['follow']
        tracked = [c for c in gz_cams if plan['cameras'][c].get('track')]
        actions.append(Node(package='ros2_car_bringup', executable='film_follow.py', output='screen',
                            parameters=[{'back': f['back'], 'up': f['up'], 'pitch': f['pitch'],
                                         'track': tracked,  # fixed spots that turn toward the car
                                         'track_xyz': [float(plan['cameras'][c][k]) for c in tracked
                                                       for k in ('x', 'y', 'z')]}]))
    if 'map' in names:
        # the map view comes from the existing scenario_record.py (1280x720, 10 fps)
        actions.append(Node(package='ros2_car_bringup', executable='scenario_record.py',
                            parameters=[{'out': f'{out}/map.mp4'}]))
    if stills:
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=recorder, on_exit=[EmitEvent(event=Shutdown(reason='stills taken'))])))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scenario', description='map, station, obstacle, lost or lost_aruco'),
        DeclareLaunchArgument('stills', default_value='false',
                              description='true = one JPEG per camera, then stop'),
        DeclareLaunchArgument('rtf', default_value='1.0',
                              description='Gazebo real-time factor; lower it if frames are lost'),
        OpaqueFunction(function=build),
    ])
