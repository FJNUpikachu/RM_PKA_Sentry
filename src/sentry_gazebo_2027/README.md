# sentry_gazebo_2027

当前哨兵仿真使用 ROS 2 Humble、Gazebo Classic 11 和 `mbot` 四轮麦克纳姆模型。
仓库根目录的 `run_sim.sh` 从 `sentry_gazebo` 安装的
`resource/config/gazebo_maps.yaml` 读取 `active_map`，然后启动
`mbot_gazebo/mbot_3d_lidar_gazebo.launch.py`。

## 当前包

| 包 | 作用 |
| --- | --- |
| `mbot_gazebo` | Gazebo Classic 启动、场地与 mbot 生成 |
| `mbot_description` | mbot SDF、URDF 和 xacro |
| `mbot_gazebo_plugins` | 四轮麦克纳姆运动学插件 |
| `velodyne_gazebo_plugins` | 仿真 PointCloud2 传感器插件 |
| `sentry_gazebo` | 安装空世界、地图配置和场地模型资源 |

## 启动

推荐从仓库根目录运行：

```bash
bash run_sim.sh
```

无图形界面：

```bash
NAV_SIM_GUI=false bash run_sim.sh
```

也可以直接启动：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch mbot_gazebo mbot_3d_lidar_gazebo.launch.py map_name:=rmuc_2025
```

`map_name` 必须存在于 `sentry_gazebo` 安装后的
`resource/config/gazebo_maps.yaml`。地图、模型、初始位姿和模型路径都从该配置解析。

## 主要话题

| 功能 | 默认话题 |
| --- | --- |
| 速度 | `/mbot/cmd_vel` |
| 里程计 | `/mbot/odom` |
| IMU | `/mbot/imu/data` |
| PointCloud2 | `/mbot/velodyne_points` |
| 时钟 | `/clock` |

`run_sim.sh` 使用 `NAV_NAMESPACE` 给机器人状态发布器加命名空间，导航入口默认使用
`red_standard_robot1`。传感器话题仍由 mbot 模型以 `/mbot/*` 发布。

## 资源保留

`sentry_gazebo` 当前保留并安装以下运行资源：

- `resource/config/gazebo_maps.yaml`
- `resource/models/`
- `resource/worlds/`
- `worlds/sentry_empty.world`

旧的独立 Sentry 模型、Velodyne 描述、遥控包和兼容 launch 已从当前运行架构移除。
