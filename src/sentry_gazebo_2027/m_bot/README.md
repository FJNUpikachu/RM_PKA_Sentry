# mbot Gazebo Classic 仿真

`mbot` 使用四轮麦克纳姆底盘、`mbot_description` 中的 SDF/URDF，以及
`mbot_gazebo_plugins` 和 `velodyne_gazebo_plugins`。当前唯一运行入口由
`mbot_gazebo/mbot_3d_lidar_gazebo.launch.py` 提供。

## 启动

```bash
cd /home/whiteink/RM_PKA_Sentry_2027
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch mbot_gazebo mbot_3d_lidar_gazebo.launch.py map_name:=rmuc_2025
```

根目录 `run_sim.sh` 会自动读取 `sentry_gazebo` 的
`resource/config/gazebo_maps.yaml`，再使用相同入口。

## 控制与传感器

底盘插件订阅 `/mbot/cmd_vel`，发布 `/mbot/odom`、`/mbot/imu/data` 和
`/mbot/velodyne_points`。导航侧通过 `fake_vel_transform` 生成最终速度指令。

```bash
ros2 topic pub /mbot/cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.2, y: 0.0}, angular: {z: 0.0}}"
```

`mbot.launch.py`、`mbot_rmuc_lidar_gazebo.launch.py` 和
`mbot_empty_world.launch.py` 只是当前入口的兼容封装。独立遥控包和旧
`controller_manager` 入口已移除。
