#!/usr/bin/env python3
"""Unified ROS 2 / Gazebo Classic 11 bringup supporting `sentry` and `mecanum` profiles."""

import os
import subprocess

import yaml
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    EnvironmentVariable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    mbot_share = FindPackageShare('mbot_description')
    mbot_share_path = get_package_share_directory('mbot_description')
    gazebo_share = FindPackageShare('gazebo_ros')
    velodyne_plugin_share = FindPackageShare('velodyne_gazebo_plugins')
    mecanum_plugin_share = FindPackageShare('mbot_gazebo_plugins')
    sentry_gazebo_share = FindPackageShare('sentry_gazebo')
    sentry_gazebo_share_path = get_package_share_directory('sentry_gazebo')

    world = LaunchConfiguration('world')

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([gazebo_share, 'launch', 'gzserver.launch.py'])
        ),
        launch_arguments={
            'world': world,
            'pause': LaunchConfiguration('paused'),
            'verbose': LaunchConfiguration('verbose'),
            'server_required': 'true',
        }.items(),
    )
    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([gazebo_share, 'launch', 'gzclient.launch.py'])
        ),
        condition=IfCondition(LaunchConfiguration('gui')),
    )

    def setup_profile_and_spawn(context, *args, **kwargs):
        profile = LaunchConfiguration('sim_profile').perform(context).strip().lower()
        if profile not in ('sentry', 'mecanum'):
            raise RuntimeError(
                f"Unknown sim_profile {profile!r}; expected 'sentry' or 'mecanum'"
            )

        map_config_file = LaunchConfiguration('map_config').perform(context)
        map_name_override = LaunchConfiguration('map_name').perform(context).strip()
        nav_namespace = LaunchConfiguration('nav_namespace').perform(context).strip()
        use_sim_time = LaunchConfiguration('use_sim_time').perform(context).strip().lower() in (
            'true', '1'
        )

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

        actions = []
        robot_name_override = LaunchConfiguration('robot_name').perform(context).strip()

        if profile == 'sentry':
            xacro_path = os.path.join(mbot_share_path, 'urdf', 'sentry_classic.urdf.xacro')
            robot_description = subprocess.run(
                ['xacro', xacro_path], capture_output=True, text=True, check=True
            ).stdout
            entity_name = robot_name_override or 'sentry'
            desc_topic = f'/{nav_namespace}/robot_description' if nav_namespace else '/robot_description'

            state_publisher = Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                name='sentry_robot_state_publisher',
                output='screen',
                namespace=nav_namespace,
                remappings=[
                    ('/tf', 'tf'),
                    ('/tf_static', 'tf_static'),
                    ('joint_states', '/joint_states'),
                ],
                parameters=[{
                    'robot_description': robot_description,
                    'publish_frequency': 100.0,
                    'use_sim_time': use_sim_time,
                }],
            )
            livox_sim_node = Node(
                package='sentry_gazebo',
                executable='livox_mid360_sim_node',
                name='livox_mid360_sim_node',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'input_lidar_topic': '/_sim/mid360_raw_points',
                    'input_imu_topic': '/_sim/mid360_raw_imu',
                    'lidar_topic': '/livox/lidar',
                    'imu_topic': '/livox/imu',
                    'lidar_frame': 'livox_frame',
                    'imu_frame': 'livox_frame',
                    'grid_h': 720,
                    'grid_v': 48,
                }],
            )
            robot_spawn = Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                name='spawn_sentry',
                output='screen',
                arguments=[
                    '-entity', entity_name,
                    '-topic', desc_topic,
                    '-x', pose_value('x', 'x', 2.0),
                    '-y', pose_value('y', 'y', 7.5),
                    '-z', pose_value('z', 'z', 0.55),
                    '-Y', pose_value('yaw', 'yaw', 0.0),
                ],
            )
            actions.extend([state_publisher, livox_sim_node])
        else:
            xacro_path = os.path.join(mbot_share_path, 'urdf', 'mbot_classic.urdf.xacro')
            robot_description = subprocess.run(
                ['xacro', xacro_path], capture_output=True, text=True, check=True
            ).stdout
            entity_name = robot_name_override or 'mbot'

            state_publisher = Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                name='mbot_robot_state_publisher',
                output='screen',
                namespace=nav_namespace,
                remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
                parameters=[{
                    'robot_description': robot_description,
                    'use_sim_time': use_sim_time,
                }],
            )
            robot_spawn = Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                name='spawn_mbot',
                output='screen',
                arguments=[
                    '-entity', entity_name,
                    '-file', os.path.join(mbot_share_path, 'mbot_classic.sdf'),
                    '-x', pose_value('x', 'x', 6.35),
                    '-y', pose_value('y', 'y', 7.62),
                    '-z', pose_value('z', 'z', 0.20),
                    '-Y', pose_value('yaw', 'yaw', 0.0),
                ],
            )
            actions.append(state_publisher)

        def start_robot(event, _context):
            if event.returncode != 0:
                return [EmitEvent(event=Shutdown(reason='Gazebo field spawn failed'))]
            return [robot_spawn]

        def check_robot(event, _context):
            if event.returncode != 0:
                return [EmitEvent(event=Shutdown(reason='Gazebo robot spawn failed'))]
            return []

        actions.extend([
            RegisterEventHandler(OnProcessExit(target_action=map_spawn, on_exit=start_robot)),
            RegisterEventHandler(OnProcessExit(target_action=robot_spawn, on_exit=check_robot)),
            map_spawn,
        ])
        return actions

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
        DeclareLaunchArgument(
            'sim_profile',
            default_value='sentry',
            description="Simulation profile: 'sentry' (tunnel sentry + Livox Mid-360) or 'mecanum' (legacy mbot + Velodyne)",
        ),
        DeclareLaunchArgument(
            'world',
            default_value=PathJoinSubstitution([sentry_gazebo_share, 'worlds', 'sentry_empty.world']),
        ),
        DeclareLaunchArgument(
            'map_config',
            default_value=os.path.join(
                sentry_gazebo_share_path, 'resource', 'config', 'gazebo_maps.yaml'
            ),
            description='YAML file selecting the Gazebo map and robot spawn pose',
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
        DeclareLaunchArgument('robot_name', default_value=''),
        DeclareLaunchArgument('x', default_value='', description='Optional robot x override'),
        DeclareLaunchArgument('y', default_value='', description='Optional robot y override'),
        DeclareLaunchArgument('z', default_value='', description='Optional robot z override'),
        DeclareLaunchArgument('yaw', default_value='', description='Optional robot yaw override'),
        gzserver,
        gzclient,
        OpaqueFunction(function=setup_profile_and_spawn),
    ])
