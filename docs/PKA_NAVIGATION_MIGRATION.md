# PKA 导航链路迁移

来源为 `wentzhao/pka_sentry_test` 的 `main` 提交 `8ac2b4c3141f1ffe5119eeb4d6bef22b387d7150`。仿真、实机导航和实车建图统一使用 `small_point_lio`。导航链为 `small_point_lio → ThetaStar → MINCO → HERO MPC`，地图定位默认关闭 GICP。`build_mapping.sh` 通过 `small_point_lio` 的 `map_save` 服务保存先验 PCD，再用 `slam_toolbox` 生成二维地图。

## 启动初值与重定位

仿真按 `sim_nav.sh` 读取当前场地的坐标约定。实机在已知地图位姿处静止启动，将 `base_footprint` 的地图坐标以米、偏航角以弧度传入 `NAV_INITIAL_MAP_X`、`NAV_INITIAL_MAP_Y`、`NAV_INITIAL_MAP_YAW`，再运行 `bash build_nav.sh`。例如，只有在确知实机起步点就是地图原点、且车头与地图 X 轴同向时，才可使用如下值。

```bash
NAV_INITIAL_MAP_X=0 NAV_INITIAL_MAP_Y=0 NAV_INITIAL_MAP_YAW=0 bash build_nav.sh
```

启动时缺少有效初值会报错。Small Point-LIO 需要静止 IMU 帧初始化，收到首帧里程计后，接口将 `odom` 对齐到当时的 `base_footprint`。`map → odom` 使用提供的初始位置和偏航角。当前静态模式下，运行中重新摆车需要重新启动定位，里程计累计误差也没有全局地图校正。

显式给相关 launch 传入 `relocalization:=true` 和现有的 `prior_pcd_file:=...` 可启动保留的 `small_gicp_relocalization`。启用 GICP 时不会启动静态 `map → odom` 发布者。独立建图与 GICP 不可同时启用。

## 参数与接口

| 项 | 仿真 | 实机 |
| --- | --- | --- |
| LiDAR 和 IMU | `/mbot/velodyne_points` 和 `/mbot/imu/data`，Classic 整帧同一时间 | `livox/lidar` 的 `CustomMsg` 和 `livox/imu`，按照 `timebase + offset_time` 处理每点 |
| LiDAR 到 IMU 平移 | `[0, 0, 0.05] m` | `[-0.011, -0.02329, 0.04412] m` |
| IMU 量纲 | `acc_norm: 9.81`，饱和阈值 `30` | `acc_norm: 1.0`，饱和阈值 `4` |
| ThetaStar | `GridBased`，8 邻域，代价权重 `10.0` | 相同 |
| MINCO | 第一阶段障碍权重 `8000`，第二阶段 `7500`，最大速度 `2.2 m/s` | 同一优化参数，车体足迹和代价地图仍按实机尺寸 |
| MPC | `100 Hz` 配置频率，`2.2 m/s`，`1.5 rad/s` | 保留本机 `50 Hz`、`2.2 m/s` 和 `1.5 rad/s` |
| 下游 | `/mbot/cmd_vel` | 原串口 `cmd_vel`，`geometry_msgs/msg/Twist` |
| 地图模型 | 仿真半径 `0.2 m`，`velodyne`，`base_link_fake`，参考仿真膨胀和体素参数 | `livox_frame`，`base_link_fake`，保留实机 `0.4 m` 半径及实际足迹 |

配准点云和里程计在帧末以相同时间戳发布。`loam_interface` 将前端的 IMU 位姿乘以 LiDAR 到 IMU 外参，再传递给生成车体 TF 的接口。点云已在前端世界系，仅转换一次世界系。两端复用 `MincoTrajectory` 的相同消息字段，当前实现对每段每轴使用六个系数，并以轨迹与路径的时间戳关联配对。保留行为树对平滑后路径的碰撞检查。

实机 MID-360 仍需录包核对 `CustomMsg.timebase` 与 IMU `header.stamp` 的时间纪元、固定偏差和消息频率。当前未运行实机。实机静态模式适用于已知地图初值，每次设置初值后应核对 `map → odom → base_footprint`。

## Gazebo Classic 启动

```bash
bash run_sim.sh
# 另一个终端，使用相同的 NAV_WORLD 和 ROS_DOMAIN_ID
bash sim_nav.sh
```

默认场地由 `sentry_gazebo/resource/config/gazebo_maps.yaml` 的 `active_map` 决定。`NAV_WORLD=rmuc_2025` 可显式覆盖它。场地生成成功后 launch 才请求生成 mbot。`sim_nav.sh` 等待 `/clock`、`/mbot/imu/data` 和 `/mbot/velodyne_points`。无需窗口时可分别设置 `NAV_SIM_GUI=false` 与 `NAV_USE_RVIZ=false`。隔离复测可给 Gazebo 设置独立的 `GAZEBO_MASTER_URI`，并给仿真与导航设置相同的独立 `ROS_DOMAIN_ID`。

默认 RMUC 2025 使用参考工程以出生点为导航 `odom` 原点的约定。其他场地若地图原点与出生位姿不同，启动 `sim_nav.sh` 时设置 `NAV_INITIAL_MAP_X`、`NAV_INITIAL_MAP_Y` 和 `NAV_INITIAL_MAP_YAW`。`/mbot/odom` 来自模拟器 `WorldPose()`，用于诊断，导航仍使用 Small Point-LIO。运行 `bash diag_sim.sh` 检查场地服务和传感器数据。
