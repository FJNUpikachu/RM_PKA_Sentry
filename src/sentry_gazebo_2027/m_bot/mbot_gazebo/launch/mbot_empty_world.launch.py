#!/usr/bin/env python3
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('mbot_gazebo'), 'launch', 'mbot_3d_lidar_gazebo.launch.py'])),
        launch_arguments={'world': PathJoinSubstitution([
            FindPackageShare('mbot_gazebo'), 'worlds', 'mbot_empty.world'])}.items())])
