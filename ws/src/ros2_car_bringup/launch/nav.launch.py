"""Start the simulation, find the car on the map, and let Nav2 drive it to a goal.

Same arguments as sim.launch.py: gui:=false hides Gazebo, rviz:=false hides RViz.
After it starts: click "2D Pose Estimate" in RViz at the car's real spot, then
"Nav2 Goal" at the spot you want. It opens the garage (step 202b) and its
saved map (step 202c); the car starts at the map origin, facing +x. Without a terminal:
  ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0}, orientation: {w: 1.0}}}}"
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
    params = os.path.join(bringup, 'config', 'nav2_params.yaml')
    rviz_config = os.path.join(bringup, 'rviz', 'nav.rviz')
    sim_time = {'use_sim_time': True}

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='false = no Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='false = no RViz window'),
        # Gazebo + map_server + amcl, from step 203, in the garage.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'localization.launch.py')),
            launch_arguments={'world': 'garage', 'map': 'garage',
                              'gui': LaunchConfiguration('gui'), 'rviz': 'false'}.items()),
        # Planner: draws the route on the global costmap (whole map).
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', parameters=[params, sim_time]),
        # Controller: steers along the route, using the local costmap (window
        # around the car). Publishes the speed on /cmd_vel, like the keyboard did.
        Node(package='nav2_controller', executable='controller_server', name='controller_server',
             output='screen', parameters=[params, sim_time]),
        # Recoveries for when the car is stuck: spin, back up, wait.
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server',
             output='screen', parameters=[params, sim_time]),
        # The brain: receives the goal (/navigate_to_pose action, or /goal_pose
        # from the RViz "Nav2 Goal" button) and tells the others what to do.
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             output='screen', parameters=[params, sim_time]),
        # Same as in localization.launch.py: wakes the nodes up in order.
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[sim_time, {'autostart': True,
                                    'node_names': ['planner_server', 'controller_server',
                                                   'behavior_server', 'bt_navigator']}]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config],
             parameters=[sim_time],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
