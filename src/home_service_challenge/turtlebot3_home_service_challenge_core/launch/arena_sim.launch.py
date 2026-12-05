#!/usr/bin/env python3
"""
Gazebo simulation of OUR arena (world generated from final_map.pgm) with the
TurtleBot3 + OpenMANIPULATOR-X model of the ROBOTIS home service challenge.

  ros2 launch turtlebot3_home_service_challenge_core arena_sim.launch.py
  ros2 launch turtlebot3_home_service_challenge_core arena_sim.launch.py x:=0.0 y:=0.0 yaw:=1.5708

Spawn pose (x, y, yaw[rad]) is in the map frame of final_map.yaml.
Then: Nav2 with use_sim:=true (default map = final_map) and
      final.launch.py mode:=sim params_file:=<core>/config/final_arena_sim.yaml
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world = PathJoinSubstitution([
        FindPackageShare('turtlebot3_home_service_challenge_core'), 'worlds', 'arena.world'])

    return LaunchDescription([
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='1.5708'),   # guess: facing +y
        DeclareLaunchArgument('start_rviz', default_value='false'),

        # robot description + ros2_control (same as the ROBOTIS home service challenge sim)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([PathJoinSubstitution([
                FindPackageShare('turtlebot3_manipulation_gazebo'), 'launch', 'base.launch.py'])]),
            launch_arguments={
                'start_rviz': LaunchConfiguration('start_rviz'),
                'prefix': '""',
                'use_sim': 'true',
            }.items(),
        ),

        # gazebo with our arena world
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([PathJoinSubstitution([
                FindPackageShare('gazebo_ros'), 'launch', 'gazebo.launch.py'])]),
            launch_arguments={'verbose': 'false', 'world': world}.items(),
        ),

        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=[
                '-topic', 'robot_description',
                '-entity', 'turtlebot3_manipulation_system',
                '-x', LaunchConfiguration('x'),
                '-y', LaunchConfiguration('y'),
                '-z', '0.0',
                '-Y', LaunchConfiguration('yaw'),
            ],
            output='screen',
        ),
    ])
