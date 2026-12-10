#!/usr/bin/env python3
"""ROS 2/Gazebo Classic bringup for the mbot with a selectable field model."""

import os

import yaml
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    EmitEvent,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command, EnvironmentVariable, FindExecutable, LaunchConfiguration, PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    mbot_share = FindPackageShare('mbot_description')
    gazebo_share = FindPackageShare('gazebo_ros')
    velodyne_plugin_share = FindPackageShare('velodyne_gazebo_plugins')
    mecanum_plugin_share = FindPackageShare('mbot_gazebo_plugins')
    sentry_gazebo_share = FindPackageShare('sentry_gazebo')
    sentry_gazebo_share_path = get_package_share_directory('sentry_gazebo')

    world = LaunchConfiguration('world')
    robot_description = Command([
        FindExecutable(name='xacro'), ' ',
        PathJoinSubstitution([mbot_share, 'urdf', 'mbot_classic.urdf.xacro']),
    ])

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([gazebo_share, 'launch', 'gzserver.launch.py'])),
        launch_arguments={'world': world, 'pause': LaunchConfiguration('paused'),
                          'verbose': LaunchConfiguration('verbose'), 'server_required': 'true'}.items())
    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([gazebo_share, 'launch', 'gzclient.launch.py'])),
        condition=IfCondition(LaunchConfiguration('gui')))
    state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        name='mbot_robot_state_publisher', output='screen',
        namespace=LaunchConfiguration('nav_namespace'),
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': LaunchConfiguration('use_sim_time')}])
    def spawn_map_and_mbot(context, *args, **kwargs):
        """Read the shared Gazebo map YAML and spawn the selected field."""
        map_config_file = LaunchConfiguration('map_config').perform(context)
        map_name_override = LaunchConfiguration('map_name').perform(context).strip()

        if not os.path.isfile(map_config_file):
            raise RuntimeError(f'Gazebo map configuration does not exist: {map_config_file}')

        with open(map_config_file, 'r', encoding='utf-8') as stream:
            config = yaml.safe_load(stream) or {}

        maps = config.get('maps', {})
        selected_map = map_name_override or config.get('active_map')
        if not selected_map:
            raise RuntimeError(
                f'No active_map was specified in Gazebo map configuration: {map_config_file}'
            )
        if selected_map not in maps:
            available = ', '.join(sorted(maps))
            raise RuntimeError(
                f'Unknown Gazebo map {selected_map!r}; available maps: {available}'
            )

        map_config = maps[selected_map]
        model_name = map_config.get('model', selected_map)
        model_file = os.path.join(
            sentry_gazebo_share_path, 'resource', 'models', model_name, 'model.sdf'
        )
        if not os.path.isfile(model_file):
            raise RuntimeError(
                f'Model for Gazebo map {selected_map!r} does not exist: {model_file}'
            )

        pose = map_config.get('robot_pose', {})

        # Keep the legacy x/y/z/yaw launch interface as an optional override.
        def pose_value(argument_name, pose_name, default):
            override = LaunchConfiguration(argument_name).perform(context).strip()
            return override or str(pose.get(pose_name, default))

        map_spawn = Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            name='spawn_gazebo_map',
            output='screen',
            arguments=[
                '-entity', f'gazebo_map_{selected_map}',
                '-file', model_file,
            ],
        )
        mbot_spawn = Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            name='spawn_mbot',
            output='screen',
            arguments=[
                '-entity', LaunchConfiguration('robot_name'),
                '-file', PathJoinSubstitution([mbot_share, 'mbot_classic.sdf']),
                '-x', pose_value('x', 'x', 6.35),
                '-y', pose_value('y', 'y', 7.62),
                '-z', pose_value('z', 'z', 0.20),
                '-Y', pose_value('yaw', 'yaw', 0.0),
            ],
        )

        def start_robot(event, _context):
            if event.returncode != 0:
                return [EmitEvent(event=Shutdown(reason='Gazebo field spawn failed'))]
            return [mbot_spawn]

        def check_robot(event, _context):
            if event.returncode != 0:
                return [EmitEvent(event=Shutdown(reason='Gazebo robot spawn failed'))]
            return []

        return [
            RegisterEventHandler(OnProcessExit(target_action=map_spawn, on_exit=start_robot)),
            RegisterEventHandler(OnProcessExit(target_action=mbot_spawn, on_exit=check_robot)),
            map_spawn,
        ]

    return LaunchDescription([
        SetEnvironmentVariable('GAZEBO_PLUGIN_PATH', [
            PathJoinSubstitution([mecanum_plugin_share, '..', '..', 'lib']), ':',
            PathJoinSubstitution([velodyne_plugin_share, '..', '..', 'lib']), ':',
            PathJoinSubstitution([gazebo_share, '..', '..', 'lib']), ':',
            EnvironmentVariable('GAZEBO_PLUGIN_PATH', default_value=''),
        ]),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', [
            PathJoinSubstitution([mbot_share, '..']), ':',
            os.path.join(sentry_gazebo_share_path, 'resource', 'models'), ':',
            EnvironmentVariable('GAZEBO_MODEL_PATH', default_value=''),
        ]),
        DeclareLaunchArgument('world', default_value=PathJoinSubstitution(
            [sentry_gazebo_share, 'worlds', 'sentry_empty.world'])),
        DeclareLaunchArgument(
            'map_config',
            default_value=os.path.join(
                sentry_gazebo_share_path, 'resource', 'config', 'gazebo_maps.yaml'
            ),
            description='YAML file selecting the Gazebo map and mbot pose',
        ),
        DeclareLaunchArgument(
            'map_name',
            default_value='',
            description='Optional map override; otherwise active_map in map_config is used',
        ),
        DeclareLaunchArgument('nav_namespace', default_value='red_standard_robot1'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('paused', default_value='false'),
        DeclareLaunchArgument('verbose', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('robot_name', default_value='mbot'),
        DeclareLaunchArgument('x', default_value='', description='Optional mbot x override'),
        DeclareLaunchArgument('y', default_value='', description='Optional mbot y override'),
        DeclareLaunchArgument('z', default_value='', description='Optional mbot z override'),
        DeclareLaunchArgument('yaw', default_value='', description='Optional mbot yaw override'),
        gzserver, gzclient, state_publisher,
        OpaqueFunction(function=spawn_map_and_mbot),
    ])
