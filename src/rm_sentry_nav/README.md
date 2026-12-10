# 2027 哨兵导航栈

本目录保存哨兵导航算法、参数和 bringup。实车与 Gazebo Classic 仿真共用
`pb2025_nav_bringup` 的 Nav2 配置，默认定位节点为 `small_point_lio`，规划与控制链为
`nav2_theta_star_planner/ThetaStarPlanner → pb_minco_smoother → hero_mpc_controller`。

## 当前主流程

```mermaid
flowchart LR
    A[run_sim.sh] --> B[mbot_gazebo]
    B --> C[mbot_description]
    B --> D[sentry_gazebo 资源]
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

图中的待运行核对关系包括 `odometry` 与 `map → odom → base_link_fake` 的话题命名空间、
传感器逐点时间、TF 发布者、速度话题和实际控制频率。

## 包与职责

| 包 | 职责 |
| --- | --- |
| `pb2025_nav_bringup` | 仿真/实车 launch、参数、地图、PCD、RViz 与行为树 |
| `small_point_lio` | 导航定位与建图共用的 Point-LIO 实现，读取雷达和 IMU |
| `loam_interface` | 将 LIO 输出统一到 `odom` |
| `sensor_scan_generation` | 生成导航里程计、扫描和底盘 TF |
| `small_gicp_relocalization` | 启用重定位时提供 `map → odom` |
| `terrain_analysis`、`terrain_analysis_ext` | 生成局部与扩展地形障碍点云 |
| `pb_nav2_plugins` | 自定义代价地图层与恢复行为 |
| `pb_minco_smoother`、`hero_mpc_controller` | MINCO 轨迹优化与 HERO MPC 跟踪 |
| `fake_vel_transform` | 生成虚拟基准帧并转换底盘速度 |
| `rm_behavior_tree` | 任务级行为树 |
| `BehaviorTree.ROS2` | `behaviortree_ros2` 与 `btcpp_ros2_interfaces` |
| `livox_ros_driver2` | 实车 Livox 驱动 |
| `pointcloud_to_laserscan`、`slam_toolbox` | 建图模式的 2D 激光与栅格地图 |

Gazebo Classic 仿真包位于 `../sentry_gazebo_2027/`，入口为 `mbot_gazebo`。
`mbot_description` 提供 mbot 描述，`sentry_gazebo` 安装当前世界、地图配置和场地模型资源。

## 启动

```bash
# 终端 1：Gazebo Classic 与 mbot
bash run_sim.sh

# 终端 2：仿真导航
bash sim_nav.sh
```

```bash
# 实车视觉、自瞄与串口
bash build_vision.sh

# 实车导航
bash build_nav.sh
```

仿真地图名由 `sentry_gazebo/resource/config/gazebo_maps.yaml` 的 `active_map` 决定。
`run_sim.sh` 和 `sim_nav.sh` 应使用同一个 `NAV_WORLD`。

## 编译

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --parallel-workers 2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

参数位置：

- 仿真：`pb2025_nav_bringup/config/simulation/nav2_params.yaml`
- 实车：`pb2025_nav_bringup/config/reality/nav2_params.yaml`
- 栅格地图：`pb2025_nav_bringup/map/{simulation,reality}/`
- 先验点云：`pb2025_nav_bringup/pcd/{simulation,reality}/`
