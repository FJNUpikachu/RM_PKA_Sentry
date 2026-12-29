# 导航维护参考

本页整理《导航传承文档》中仍适用的经验。参数和启动关系以当前分支的源码、安装配置和运行结果为准。

## 开发与调试

- 实机和仿真分别使用 `pb2025_nav_bringup/config/reality/nav2_params.yaml` 和 `pb2025_nav_bringup/config/simulation/nav2_params.yaml`。路径通过 ROS 包的 share 目录解析。换机后核对行为树 XML、地图 YAML 和先验 PCD 是否安装成功。
- 地图尺寸按米核对。栅格 YAML 的 `resolution` 是米每像素，`origin` 是栅格原点在 `map` 里的 `[x, y, yaw]`。换地图时核对 Gazebo 世界、机器人出生点、二维地图与 PCD 的比例和原点。
- 更换雷达或调整安装角度后，核对驱动消息格式、点内时间单位、URDF、Point-LIO 外参与重力配置。先用静止点云确认地面姿态，再用动态点云检查去畸变效果。
- 用配准点云做地形分析。`terrain_map` 和 `terrain_map_ext` 的消息帧是 `odom`，代价地图中的 `sensor_frame` 定义观测原点。车体尺寸变化时一起核对两张代价地图的足迹和膨胀层。
- 仿真先运行 `run_sim.sh`，再运行 `sim_nav.sh`。`run_sim.sh` 通过 `mbot_gazebo` 启动 Gazebo Classic，并加载 `mbot_description` 与 `sentry_gazebo` 场地资源。TF 缺失时先检查 `/clock`、`/mbot/imu/data` 和 `/mbot/velodyne_points`，再检查 `registered_scan`、`odometry` 和 `/red_standard_robot1/tf`。速度问题按 `cmd_vel_controller`、`cmd_vel_nav2_result`、`cmd_vel` 顺序排查。
- 多个 Gazebo Classic 实例应使用不同的 `GAZEBO_MASTER_URI`，并行 ROS 2 环境使用不同的 `ROS_DOMAIN_ID`。`diag_sim.sh` 检查 `/spawn_entity`、时钟、IMU、点云和底盘里程计。
- ROS 底盘指令使用 m/s 和 rad/s。实际速度应和指令分别记录。实车速度比例、自旋中的速度方向及延迟需要用硬件反馈核对。

```mermaid
flowchart LR
    A[run_sim.sh] --> B[mbot_gazebo]
    B --> C[mbot_description]
    B --> D[sentry_gazebo 地图与模型资源]
    B --> E[Gazebo Classic<br/>velodyne_points 与 imu/data]
    F[sim_nav.sh] --> G[pb2025_nav_bringup]
    E --> G
    G --> H[small_point_lio]
    H --> I[loam_interface 与 sensor_scan_generation]
    I --> J[nav2_theta_star_planner/ThetaStarPlanner]
    J --> K[pb_minco_smoother]
    K --> L[hero_mpc_controller]
    L --> M[fake_vel_transform]
    M --> N[cmd_vel]
    N --> B
    N --> O[rm_serial_driver]
    P[build_vision.sh] --> Q[rm_bringup]
    Q --> O
    R[build_nav.sh] --> S[pb2025_nav_bringup reality]
    S --> T[livox_ros_driver2]
```

默认规划器是 `nav2_theta_star_planner/ThetaStarPlanner`。默认定位模式由
`small_point_lio` 产生局部里程计，`small_gicp_relocalization` 在 `relocalization:=true`
时发布 `map → odom`，否则由静态 TF 提供地图初值。`rm_serial_driver` 只由 `rm_bringup`
启动，实车导航前必须先运行视觉入口。`cmd_vel` 使用无时间戳的 `Twist`，转换节点转发时使用
最新且足够新鲜的里程计 yaw。`odometry`、`map → odom → base_link_fake`、话题命名空间和
实际控制频率需在运行时核对。

`build_mapping.sh` 同样使用 `small_point_lio`。建图入口会启用 `save_pcd`，在退出前调用
`/small_point_lio/map_save` 保存 `pb2025_nav_bringup/pcd/reality/<world>.pcd`，再通过
`slam_toolbox` 和 `map_saver_cli` 保存二维栅格地图。

## 学习资料

- 《视觉 SLAM 十四讲》可用于查阅坐标变换、状态估计和点云配准。
- [Point-LIO 源码](https://github.com/hku-mars/Point-LIO)可结合传感器类型、时间单位和外参配置阅读。
- [Nav2 文档](https://docs.nav2.org/)与 [BehaviorTree.CPP 文档](https://www.behaviortree.dev/docs/intro)可用于核对插件接口、生命周期和行为树节点语义。阅读代码时优先核对本仓库使用的 ROS 2 Humble 版本。
