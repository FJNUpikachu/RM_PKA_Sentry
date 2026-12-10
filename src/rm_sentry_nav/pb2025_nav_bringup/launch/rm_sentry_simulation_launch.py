# Copyright 2025 Lihan Chen
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.


import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PythonExpression, TextSubstitution
from launch_ros.actions import Node


def launch_arg_is_true(name):
    return IfCondition(
        PythonExpression(["'", LaunchConfiguration(name), "'.strip().lower() in ('true', '1')"])
    )


def launch_arg_is_false(name):
    return IfCondition(
        PythonExpression(
            ["'", LaunchConfiguration(name), "'.strip().lower() not in ('true', '1')"]
        )
    )


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory("pb2025_nav_bringup")
    launch_dir = os.path.join(bringup_dir, "launch")

    behaviortree_dir = get_package_share_directory("rm_behavior_tree")
    behavior_launch_dir = os.path.join(behaviortree_dir, "launch")

    # Create the launch configuration variables
    namespace = LaunchConfiguration("namespace")
    mapping = LaunchConfiguration("mapping")
    world = LaunchConfiguration("world")
    map_yaml_file = LaunchConfiguration("map")
    prior_pcd_file = LaunchConfiguration("prior_pcd_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    autostart = LaunchConfiguration("autostart")
    use_composition = LaunchConfiguration("use_composition")
    use_respawn = LaunchConfiguration("use_respawn")
    rviz_config_file = LaunchConfiguration("rviz_config_file")
    use_rviz = LaunchConfiguration("use_rviz")
    scd_directory = LaunchConfiguration("scd_directory")
    pose_file = LaunchConfiguration("pose_file")
    pgm_map_file = LaunchConfiguration("pgm_map_file")
    style = LaunchConfiguration("style")

    # Declare the launch arguments
    # red_standard_robot1
    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace",
        default_value="red_standard_robot1",
        description="Top-level namespace",
    )

    declare_mapping_cmd = DeclareLaunchArgument(
        "mapping",
        default_value="False",
        description="Whether run a MAPPING. If True, it will start mapping",
    )

    declare_world_cmd = DeclareLaunchArgument(
        "world",
        default_value="rmuc_2025",
        description="Select world: 'rmul_2024' or 'rmuc_2024' or 'rmul_2025' or 'rmuc_2025' (map file share the same name as the this parameter)",
    )

    declare_map_yaml_cmd = DeclareLaunchArgument(
        "map",
        default_value=[
            TextSubstitution(text=os.path.join(bringup_dir, "map", "simulation", "")),
            world,
            TextSubstitution(text=".yaml"),
        ],
        description="Full path to map file to load",
    )

    declare_pgm_map_file_cmd = DeclareLaunchArgument(
        "pgm_map_file",
        default_value=[
            TextSubstitution(text=os.path.join(bringup_dir, "map", "simulation", "")),
            world,
            TextSubstitution(text=".pgm"),
        ],
        description="Full path to map file to load",
    )

    declare_prior_pcd_file_cmd = DeclareLaunchArgument(
        "prior_pcd_file",
        default_value=[
            TextSubstitution(text=os.path.join(bringup_dir, "pcd", "simulation", "")),
            world,
            TextSubstitution(text=".pcd"),
        ],
        description="Full path to prior pcd file to load",
    )

    declare_scd_directory_cmd = DeclareLaunchArgument(
        "scd_directory",
        default_value=[
            # TextSubstitution(text=os.path.join(bringup_dir, "SCD", "simulation", "")),
            # world,
        ],
        description="Full path to map file to load",
    )

    declare_pose_file_cmd = DeclareLaunchArgument(
        "pose_file",
        default_value=[
            # TextSubstitution(text=os.path.join(bringup_dir, "pose", "simulation", "")),
            # world,
            # TextSubstitution(text=".txt"),
        ],
        description="Full path to prior pcd file to load",
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="True",
        description="Use simulation (Gazebo) clock if True",
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(
            bringup_dir, "config", "simulation", "nav2_params.yaml"
        ),
        description="Full path to the ROS2 parameters file to use for all launched nodes",
    )

    declare_autostart_cmd = DeclareLaunchArgument(
        "autostart",
        default_value="true",
        description="Automatically startup the nav2 stack",
    )

    declare_use_composition_cmd = DeclareLaunchArgument(
        "use_composition",
        default_value="False",
        description="Whether to use composed bringup. Disabled by default because the "
        "Classic simulation frontend also launches several standalone custom nodes.",
    )

    declare_use_respawn_cmd = DeclareLaunchArgument(
        "use_respawn",
        default_value="False",
        description="Whether to respawn if a node crashes. Applied when composition is disabled.",
    )

    declare_rviz_config_file_cmd = DeclareLaunchArgument(
        "rviz_config_file",
        default_value=os.path.join(bringup_dir, "rviz", "12.rviz"),
        description="Full path to the RVIZ config file to use",
    )

    declare_use_rviz_cmd = DeclareLaunchArgument(
        "use_rviz", default_value="True", description="Whether to start RVIZ"
    )

    declare_style_cmd = DeclareLaunchArgument(
        "style",
        default_value="test5",
    )

    rviz_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "rviz_launch.py")),
        condition=launch_arg_is_true("use_rviz"),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
            "rviz_config": rviz_config_file,
            "rviz_software_rendering": EnvironmentVariable(
                "RVIZ_LIBGL_ALWAYS_SOFTWARE", default_value="0"
            ),
        }.items(),
    )

    bringup_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "bringup_launch.py")),
        launch_arguments={
            "namespace": namespace,
            "mapping": mapping,
            "relocalization": LaunchConfiguration("relocalization"),
            **{f"initial_map_{axis}": LaunchConfiguration(f"initial_map_{axis}")
               for axis in ("x", "y", "yaw")},
            "map": map_yaml_file,
            "prior_pcd_file": prior_pcd_file,
            "mapping_pcd_file": LaunchConfiguration("mapping_pcd_file"),
            "use_sim_time": use_sim_time,
            "params_file": params_file,
            "autostart": autostart,
            "use_composition": use_composition,
            "use_respawn": use_respawn,
            "scd_directory":scd_directory,
            "pose_file":pose_file,
            "pgm_map_file":pgm_map_file,

        }.items(),
    )

    joy_teleop_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "joy_teleop_launch.py")),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
            "joy_config_file": params_file,
        }.items(),
    )

    start_rm_serial_node = Node(
        package='rm_serial_driver',  # 替换为实际的包名
        executable='rm_serial_driver_node',  # 替换为实际的可执行文件名
        name='rm_serial_node',  # 节点名称
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            # 这里可以添加其他需要的参数
        }]
    )

    behaviortree_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(behavior_launch_dir, "rm_behavior_tree.launch.py")),
        condition=launch_arg_is_false("mapping"),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "style": style,
        }.items(),
    )


    ld = LaunchDescription()
    ld.add_action(SetEnvironmentVariable('OMP_NUM_THREADS', '4')) 
    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(DeclareLaunchArgument("relocalization", default_value="false"))
    for axis in ("x", "y", "yaw"):
        ld.add_action(DeclareLaunchArgument(
            f"initial_map_{axis}",
            default_value=EnvironmentVariable(f"NAV_INITIAL_MAP_{axis.upper()}", default_value="0.0"),
        ))
    ld.add_action(declare_world_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_prior_pcd_file_cmd)
    ld.add_action(declare_scd_directory_cmd)
    ld.add_action(declare_pose_file_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_rviz_config_file_cmd)
    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(declare_mapping_cmd)
    ld.add_action(DeclareLaunchArgument(
        "mapping_pcd_file", default_value="sim_map.pcd",
        description="Output PCD path used when mapping is enabled",
    ))
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(declare_pgm_map_file_cmd)
    ld.add_action(declare_style_cmd)

    # Add the actions to launch all of the navigation nodes
    ld.add_action(bringup_cmd)
    ld.add_action(joy_teleop_cmd)
    ld.add_action(rviz_cmd)
    # ld.add_action(behaviortree_cmd)
    # ld.add_action(start_rm_serial_node)

    return ld
