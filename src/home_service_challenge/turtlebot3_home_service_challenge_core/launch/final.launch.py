#!/usr/bin/env python3
"""
Final project bringup (everything except Nav2 / robot bringup).

  ros2 launch turtlebot3_home_service_challenge_core final.launch.py mode:=sim
  ros2 launch turtlebot3_home_service_challenge_core final.launch.py mode:=real

Starts: aruco_tracker, aruco_parking, hsc_arm (no MoveIt), final_core
Config : config/final_sim.yaml or config/final_real.yaml (override with params_file:=...)
Do NOT run servo.launch.py at the same time (both command arm_controller).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    mode = LaunchConfiguration('mode').perform(context)
    if mode not in ('sim', 'real'):
        raise RuntimeError("mode must be 'sim' or 'real'")
    params_file = LaunchConfiguration('params_file').perform(context)
    if not params_file:
        params_file = os.path.join(
            get_package_share_directory('turtlebot3_home_service_challenge_core'),
            'config', f'final_{mode}.yaml')
    use_sim_time = {'use_sim_time': mode == 'sim'}
    start_arm = LaunchConfiguration('start_arm').perform(context).lower() == 'true'

    nodes = [
        Node(package='turtlebot3_home_service_challenge_aruco', executable='aruco_tracker',
             name='aruco_tracker', output='screen', parameters=[params_file, use_sim_time]),
        Node(package='turtlebot3_home_service_challenge_aruco', executable='aruco_parking',
             name='aruco_parking', output='screen', parameters=[params_file, use_sim_time]),
        Node(package='turtlebot3_home_service_challenge_core', executable='final_core',
             name='final_core', output='screen', parameters=[params_file, use_sim_time]),
    ]
    if start_arm:
        nodes.append(
            Node(package='turtlebot3_home_service_challenge_core', executable='hsc_arm',
                 name='hsc_arm', output='screen', parameters=[params_file, use_sim_time]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='sim', description='sim | real'),
        DeclareLaunchArgument('params_file', default_value='',
                              description='override YAML (default config/final_<mode>.yaml)'),
        DeclareLaunchArgument('start_arm', default_value='true',
                              description='false: arm node not started (e.g. while jogging)'),
        OpaqueFunction(function=launch_setup),
    ])
