# Gazebo 仿真驾驶与地图导入

本项目的 Gazebo Classic 小车可以用键盘驾驶。按键输入在运行键盘遥控的 **WSL 终端**里，Gazebo 窗口用于看车辆和场地，RViz 用于看导航、点云和建图结果。

## 1. 启动仿真

在 WSL 中进入工作区。只想试开车或查看场地时，运行：

```bash
cd /home/whiteink/RM_PKA_Sentry_2027
NAV_WORLD=rmuc_2025 bash run_sim.sh
```

如果要一边开车一边建图，用下面这条命令作为启动入口。它会启动 Gazebo，并在仿真时钟、IMU 和雷达点云就绪后启动建图与 RViz：

```bash
NAV_WORLD=rmuc_2025 bash sim_mapping.sh
```

等 Gazebo 里出现小车，终端出现 `ROS 2 mecanum drive ready` 后再开车。如果你要使用 RViz 的 **Nav2 Goal** 自动驾驶，先运行 `run_sim.sh`，再在另一个终端用同一个 `NAV_WORLD` 运行 `sim_nav.sh`。手动驾驶时先取消正在执行的导航目标，避免键盘和 Nav2 同时给底盘发指令。

## 2. 用键盘开车

另开一个 WSL 终端并运行：

```bash
cd /home/whiteink/RM_PKA_Sentry_2027
bash sim_teleop.sh
```

脚本会加载 ROS 2 Humble 环境。启动后把输入焦点留在这个终端，直接按字母键。

| 按键 | 车辆动作 |
| --- | --- |
| `W` / `S` | 按车头方向前进 / 后退 |
| `A` / `D` | 保持车头朝向，向左 / 向右横移 |
| `Q` / `E` | 原地左转 / 右转 |
| `空格` | 停车 |
| `Ctrl+C` | 退出键盘遥控 |

遥控脚本向 `/mbot/cmd_vel` 发布 `geometry_msgs/msg/Twist`，平移速度为 `0.3 m/s`，转速为 `0.6 rad/s`。终端通过按键重复维持运动，`0.35` 秒没有新的方向键输入就发送零速。若系统的首次按键重复延迟较长，长按刚开始时可能会短暂停顿。方向相对于车头，车辆掉头后按 `W` 仍会朝车头方向走。建图时遇到窄口可以分几次短按，用空格主动停车。 [键盘遥控源码](../scripts/sim_teleop.py)

### 用 ROS 2 命令试车

在已加载 ROS 环境的终端发送一小段前进指令。下面的命令以 `10 Hz` 发布 10 次，目标前进速度为 `0.2 m/s`，随后主动发送一条停车指令：

```bash
ros2 topic pub --rate 10 --times 10 /mbot/cmd_vel \
  geometry_msgs/msg/Twist '{linear: {x: 0.2}}'
ros2 topic pub --once /mbot/cmd_vel geometry_msgs/msg/Twist '{}'
```

如果车不动，先确认 Gazebo 正在播放，并用 `ros2 topic info /mbot/cmd_vel` 检查底盘订阅者是否出现。再用 `ros2 topic echo /mbot/cmd_vel` 看按键是否发出非零速度。

## 3. 建图完成后保存

在 RViz 看到地图开始更新后，低速驶过要采集的区域。完成后先停车，直接按 `Ctrl+C`。`sim_mapping.sh` 会在关闭 Gazebo 和建图节点之前自动保存 PCD 与二维栅格地图。保存期间请等待终端出现保存成功提示。也可以在退出前手动执行脚本启动时打印的两条保存命令。

- 第一条将二维栅格保存为 `map.yaml` 和 `map.pgm`。
- 第二条请求 `small_point_lio` 把累计点云保存为 `map.pcd`。等到终端出现 `save pcd success`，并确认文件已经生成，再退出仿真。

每次一键建图都使用独立的输出目录 `log/sim_mapping/<时间戳>-<随机后缀>/`。脚本启动时会打印绝对路径。 [仿真建图脚本](../sim_mapping.sh#L10)

## 4. Gazebo 导入场地要什么文件

| 想做什么 | 使用的文件 | 本项目的加载方式 |
| --- | --- | --- |
| 加载整个 Gazebo 世界 | `.world` 文件，内容是 SDF XML | 定义地面、重力、光照、物理参数和初始模型。本项目默认启动 `sentry_empty.world`。 |
| 把 RMUC 场地放进世界 | 模型目录，入口为 `model.sdf` | `run_sim.sh` 按 `gazebo_maps.yaml` 选场地，再由 launch 将场地模型生成到世界里。 |
| 给场地模型提供形状 | 例如 `.stl` 或 `.dae` 网格 | 由 `model.sdf` 引用。`visual` 负责显示，`collision` 提供碰撞几何。 |
| 让 Nav2 在二维地图上规划 | `map.yaml` + `map.pgm` | 由 `sim_nav.sh` 和 Nav2 的 `map_server` 加载。YAML 指向 PGM，并记录分辨率和原点。 |
| 用先验点云做重定位 | `.pcd` | 给可选的 `small_gicp_relocalization` 使用。 |

`map.yaml`、`map.pgm` 和 `map.pcd` 是导航或建图数据。要让 Gazebo 中出现能被看到、能碰到的墙和隧道，需要由 SDF 描述场地几何。

### 用现有的 RMUC 场地

```bash
NAV_WORLD=rmuc_2025 bash run_sim.sh
```

长期修改默认场地时，编辑 [gazebo_maps.yaml](../src/sentry_gazebo_2027/resource/config/gazebo_maps.yaml#L4) 的 `active_map`。其中 `robot_pose.x/y/z/yaw` 是车在 **Gazebo 世界**中的生成位置和朝向。导航栅格 `map.yaml` 的 `origin` 描述的是地图图像在导航坐标系中的摆放，两处参数各自生效。

### 加入自己的 STL 场地

1. 在 `src/sentry_gazebo_2027/resource/models/` 下新建自己的模型目录。参考 `rmuc_2025/`，放入 `model.sdf`、`model.config` 及 `meshes/` 下的网格。
2. 在 `model.sdf` 的 `visual` 与 `collision` 中引用网格，例如 `model://my_field/meshes/field.stl`。核对网格尺度、朝向和地面高度，尤其是毫米导出的模型。
3. 在 [gazebo_maps.yaml](../src/sentry_gazebo_2027/resource/config/gazebo_maps.yaml#L6) 的 `maps` 下增加 `my_field`，设置 `model: my_field` 和无碰撞的 `robot_pose`。
4. 重新构建 `sentry_gazebo` 以安装新增资源，然后以 `NAV_WORLD=my_field bash run_sim.sh` 看场地，或以 `NAV_WORLD=my_field bash sim_mapping.sh` 采集导航地图。
5. 若要用 `NAV_WORLD=my_field bash sim_nav.sh` 导航，将已核对尺寸、原点和方向的二维地图放到 `src/rm_sentry_nav/pb2025_nav_bringup/map/simulation/`，命名为 `my_field.yaml` 和 `my_field.pgm`。将 YAML 的 `image` 改为 `my_field.pgm`，再构建 `pb2025_nav_bringup` 安装资源。

如果拿到的是完整 `.world` 文件，可以通过仿真 launch 的 `world` 参数指定它。当前 `run_sim.sh` 的 `NAV_WORLD` 接收配置表内的**场地名**，而且对应的 launch 还会额外生成场地模型。若 `.world` 已经包含整个场地，需要避免再生成一份重叠的场地。 [Gazebo launch](../src/sentry_gazebo_2027/m_bot/mbot_gazebo/launch/mbot_3d_lidar_gazebo.launch.py#L59)
