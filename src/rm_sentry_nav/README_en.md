# 2027 Sentry Navigation Stack

This directory contains the sentry navigation algorithms, parameters, and bringup. The
physical robot and Gazebo Classic simulation share `pb2025_nav_bringup`. The default
localization node is `small_point_lio`, followed by
`nav2_theta_star_planner/ThetaStarPlanner → pb_minco_smoother → hero_mpc_controller`.

## Current Flow

```mermaid
flowchart LR
    A[run_sim.sh] --> B[mbot_gazebo]
    B --> C[mbot_description]
    B --> D[sentry_gazebo resources]
    B --> E[Gazebo Classic<br/>velodyne_points + imu/data]
    F[sim_nav.sh] --> G[pb2025_nav_bringup]
    E --> G
    G --> H[small_point_lio]
    H --> I[loam_interface + sensor_scan_generation]
    I --> J[nav2_theta_star_planner/ThetaStarPlanner]
    J --> K[pb_minco_smoother]
    K --> L[hero_mpc_controller]
    L --> M[fake_vel_transform]
    M --> N[cmd_vel]
```

The remaining runtime checks cover `odometry` and `map → odom → base_link_fake` topic
namespaces, per-point sensor timing, TF owners, velocity topics, and measured control rates.

## Packages

| Package | Responsibility |
| --- | --- |
| `pb2025_nav_bringup` | Simulation/reality launch, parameters, maps, PCD, RViz, and behavior trees |
| `small_point_lio` | Shared Point-LIO implementation for navigation and mapping |
| `loam_interface` | Aligns LIO output to `odom` |
| `sensor_scan_generation` | Produces navigation odometry, scans, and chassis TF |
| `small_gicp_relocalization` | Provides `map → odom` when relocalization is enabled |
| `terrain_analysis`, `terrain_analysis_ext` | Local and extended terrain obstacle clouds |
| `pb_nav2_plugins` | Custom costmap layers and recovery behavior |
| `pb_minco_smoother`, `hero_mpc_controller` | MINCO trajectory optimization and HERO MPC tracking |
| `fake_vel_transform` | Virtual reference frame and velocity conversion |
| `rm_behavior_tree` | Mission-level behavior tree |
| `BehaviorTree.ROS2` | `behaviortree_ros2` and `btcpp_ros2_interfaces` |
| `livox_ros_driver2` | Physical Livox driver |
| `pointcloud_to_laserscan`, `slam_toolbox` | 2D scan and grid-map generation in mapping mode |

Gazebo Classic packages live in `../sentry_gazebo_2027/`. `mbot_gazebo` is the simulation
entry, `mbot_description` provides the mbot model, and `sentry_gazebo` installs the current
world, map configuration, and field-model resources.

## Run

```bash
# Terminal 1: Gazebo Classic and mbot
bash run_sim.sh

# Terminal 2: simulation navigation
bash sim_nav.sh
```

```bash
# Physical vision, auto-aim, and serial chain
bash build_vision.sh

# Physical navigation
bash build_nav.sh
```

The active simulation map comes from `active_map` in
`sentry_gazebo/resource/config/gazebo_maps.yaml`. Use the same `NAV_WORLD` value for
`run_sim.sh` and `sim_nav.sh`.

## Build

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --parallel-workers 2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```
