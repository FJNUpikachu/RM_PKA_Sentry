# RM 哨兵导航 —— 使用说明

本工作区（`202610_Provincial_Competition`）里**所有与导航、导航仿真相关的包都放在 `src/rm_sentry_nav/` 下**，
其他目录（`rm_auto_aim/`、`rm_hardware_driver/`、`rm_utils/`、`rm_interfaces/` …）属于自瞄/硬件/公共库，与导航启动无关。

```
src/
├── rm_sentry_nav/                 # ★ 导航 + 导航仿真（本说明涉及的全部内容）
│   ├── pb2025_nav_bringup/        #   启动文件与参数（仿真/实车两套 config、map、pcd、rviz）
│   ├── rmu_gazebo_simulator/      #   仿真器（Ignition Gazebo 世界 + 机器人 spawn）
│   ├── pb2025_robot_description/  #   机器人 URDF/SDF（仿真模型来源）
│   ├── rmoss_interfaces/          #   仿真相关消息
│   ├── rmoss_core/                #   rmoss_base / rmoss_cam / rmoss_util …
│   ├── rmoss_gazebo/              #   rmoss_gz_base / rmoss_gz_bridge / rmoss_gz_plugins …
│   ├── rmoss_gz_resources/        #   场地/模块模型资源
│   ├── sdformat_tools/            #   SDF ↔ URDF 工具
│   ├── point_lio/                 #   激光里程计
│   ├── small_gicp_relocalization/ #   先验点云重定位
│   ├── loam_interface/            #   lidar_odom → odom 坐标变换
│   ├── sensor_scan_generation/    #   发布 odometry 与 odom→chassis
│   ├── terrain_analysis/          #   近处地形分析（terrain_map）
│   ├── terrain_analysis_ext/      #   远处地形分析（terrain_map_ext）
│   ├── fake_vel_transform/        #   虚拟 gimbal_yaw_fake 坐标系
│   ├── pb_omni_pid_pursuit_controller/  # 路径跟踪控制器
│   ├── pb_nav2_plugins/           #   自定义 costmap 层 / behavior
│   ├── rm_behavior_tree/          #   行为树插件
│   ├── BehaviorTree.ROS2/         #   behaviortree_ros2 / btcpp_ros2_interfaces
│   ├── pointcloud_to_laserscan/   #   点云转 LaserScan（SLAM 模式用）
│   ├── goal_approach_controller/  #   接近目标点控制器
│   ├── pb_teleop_twist_joy/       #   手柄遥控
│   ├── livox_ros_driver2/         #   实车 Livox 雷达驱动
│   ├── ign_sim_pointcloud_tool/   #   仿真点云 → velodyne 格式（给 point_lio）
│   └── pb2025_sentry_nav/         #   功能包描述
└── rm_auto_aim/ rm_bringup/ rm_hardware_driver/ rm_interfaces/ rm_robot_description/ rm_utils/ rm_upstart/
```

---

## 一、编译

```bash
# 方式 A：一键脚本（编译整个工作区，最后会启动实车 bringup）
bash build_vision.sh

# 方式 B：只编译、不启动任何节点（导航开发常用）
cd ~/202610_Provincial_Competition
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --parallel-workers 2
```

> `--symlink-install` 会把 `launch/`、`config/*.yaml`、`map/`、`rviz/` 等以符号链接方式装到 `install/`，
> **所以改 launch、改 yaml 参数都不需要重新编译**，重启对应的 launch 即可生效。

---

## 二、仿真模式

> 仿真需要**两个终端**：一个跑 Gazebo 世界，一个跑导航栈。顺序不能颠倒。

### 2.1 仿真 + 导航（最常用）

```bash
# 终端 1：启动 Gazebo 仿真世界（脚本会自动让仿真开始步进）
LIBGL_ALWAYS_SOFTWARE=1 bash run_sim.sh
#   等到出现： [run_sim] 已自动开始仿真（等价于点 Gazebo 左下角橙红色「启动」按钮）

# 终端 2：启动导航栈
bash sim_nav.sh
```

**先确认仿真数据在流**（终端 2 里执行，没有数据就先别起导航）：

```bash
ros2 topic hz /red_standard_robot1/livox/lidar     # ≈20 Hz
ros2 topic hz /red_standard_robot1/livox/imu       # ≈200 Hz
```

导航起来后（`point_lio` 需要几秒收 IMU 完成初始化）再验证：

```bash
ros2 topic hz /red_standard_robot1/odometry        # 有数据 ⇒ TF 链通
ros2 run tf2_ros tf2_echo odom gimbal_yaw_fake     # 能打印变换
```

然后即可在 rviz 里用 `Nav2 Goal` 发目标点。

**可覆盖的环境变量**（`sim_nav.sh`）：

| 变量 | 默认 | 说明 |
|---|---|---|
| `NAV_WORLD` | `rmuc_2025` | 世界名，同时决定地图与先验点云文件名 |
| `NAV_SLAM` | `False` | 是否启动 SLAM（建图） |

```bash
NAV_WORLD=rmul_2025 bash sim_nav.sh        # 换成 rmul_2025 世界
```

### 2.2 仿真 + 建图（SLAM）

```bash
# 终端 1
bash run_sim.sh

# 终端 2：开启 slam_toolbox
NAV_SLAM=True bash sim_nav.sh

# 保存栅格地图（在跑完之后）
ros2 run nav2_map_server map_saver_cli -f <地图名> --ros-args -r __ns:=/red_standard_robot1
# 保存到 src/rm_sentry_nav/pb2025_nav_bringup/map/simulation/<地图名>.{pgm,yaml}
```

### 2.3 多机仿真

需要 `gz_world.yaml` 里对应的世界配置了多台机器人（例如 `rmul_2024` 有两台）。

```bash
# 终端 1
bash run_sim.sh

# 终端 2
ros2 launch pb2025_nav_bringup rm_multi_sentry_simulation_launch.py \
  world:=rmul_2024 \
  robots:="red_standard_robot1={x: 0.0, y: 0.0, yaw: 0.0}; blue_standard_robot1={x: 5.6, y: 1.4, yaw: 3.14};"
```

### 2.4 直接调 launch（不用脚本）

脚本只是薄封装，等价命令如下：

```bash
bash run_sim.sh   ≡  ros2 launch rmu_gazebo_simulator bringup_sim.launch.py
bash sim_nav.sh   ≡  ros2 launch pb2025_nav_bringup rm_sentry_simulation_launch.py world:=rmuc_2025 slam:=False
```

---

## 三、实车模式

> ⚠️ **前置条件**
> - **实车导航（`build_nav.sh`）**：**必须**另开终端先启动自瞄套件
>   （`bash build_vision.sh` 或 `ros2 launch rm_bringup bringup.launch.py`）。
>   原因：云台/底盘 TF 由**下位机经串口上报**（`rm_serial_driver` 的 `tf_broadcaster`），
>   而该节点只在 `rm_bringup` 里启动（导航 launch 里的 serial 节点被注释掉了）；导航下发 `cmd_vel` 也走串口。
> - **实车建图（`build_mapping.sh`）**：**不需要**。`slam_launch.py` 只跑
>   `point_lio` + `pointcloud_to_laserscan` + `slam_toolbox`，不依赖云台 TF。
>   只有想用 `cmd_vel` 遥控底盘时才需要另起自瞄套件（用遥控器/手推则不必）。
>
> ```bash
> # ---- 实车导航（两个终端）----
> bash build_vision.sh     # 终端 1，常驻：相机 + 自瞄 + serial_driver（TF / cmd_vel）
> bash build_nav.sh        # 终端 2
>
> # ---- 实车建图（单终端即可）----
> bash build_mapping.sh
> ```
>
> 数据流与细节见 **3.4 节**。

实车用 `rm_sentry_reality_launch.py`（`use_sim_time=False`、`use_robot_state_pub=True`）。

### 3.1 建图

```bash
bash build_mapping.sh
#   ≡ ros2 launch pb2025_nav_bringup rm_sentry_reality_launch.py \
#       world:=rmul_2026 slam:=True use_composition:=False \
#       use_robot_state_pub:=True use_respawn:=True style:=RMUL33333

# 建图过程中（★ 不要先 Ctrl-C），另开一个终端保存地图：
#   注意：实车 launch 的 namespace 默认为空，所以这里【不需要】 -r __ns:=/red_standard_robot1
ros2 run nav2_map_server map_saver_cli -f src/rm_sentry_nav/pb2025_nav_bringup/map/reality/lab2
```

> - 保存地图**必须在 SLAM 还在运行时**执行：`/map` 是 `slam_toolbox` 发布的，建图终端 Ctrl-C 之后就没了。
> - 会生成 `<地图名>.pgm` 与 `<地图名>.yaml` 两个文件，之后实车导航用 `NAV_WORLD=<地图名> bash build_nav.sh` 加载。
> - 实车建图**不需要**启动自瞄（原因与串口注意事项见 3.4 节）。

### 3.2 导航

```bash
bash build_nav.sh
#   ≡ ... rm_sentry_reality_launch.py world:=rmul_2026 slam:=False ...
```

**可覆盖的环境变量**（`build_nav.sh` / `build_mapping.sh`）：

| 变量 | 默认 | 说明 |
|---|---|---|
| `NAV_WORLD` | `rmul_2026` | 地图/点云名字（实车按名字找 `map/reality/` 与 `pcd/reality/`） |
| `NAV_STYLE` | `RMUL33333` | 启动风格参数，透传给 launch 的 `style` |

### 3.3 只跑视觉（不含导航）

```bash
bash build_vision.sh          # 编译完成后会 ros2 launch rm_bringup bringup.launch.py
```

### 3.4 建图/导航需要启动自瞄吗？

**建图不需要；导航需要。** 建图时两条链路是独立的：

| | 雷达导航链路 | 视觉自瞄链路 |
|---|---|---|
| 启动方式 | `build_mapping.sh` / `build_nav.sh` | `bash build_vision.sh`（末尾 `ros2 launch rm_bringup bringup.launch.py`） |
| 传感器 | Livox mid360（`livox_ros_driver2`，**导航 launch 自带**） | 工业相机（`rm_hik/rm_dahua_camera_driver`） |
| 主要节点 | `point_lio` → `loam_interface` → `slam_toolbox` / Nav2 | `armor_detector` → `armor_solver` |
| TF 来源 | `rm_sentry_reality_launch.py` 内置的两个 `robot_state_publisher` + `sensor_scan_generation` | 同上 |

建图只依赖：雷达点云 → `point_lio` 里程计 → `slam_toolbox`，与相机/自瞄完全无关，所以单独跑
`bash build_mapping.sh` 就够了。

⚠️ **注意串口冲突**：`rm_sentry_reality_launch.py` 与 `rm_bringu作电脑上重连一次 192.168.43.54:4000，然后在 PC 上看结果：p/bringup.launch.py` **各自都会启动
`rm_serial_driver`**，两个进程同时打开同一个 `/dev/ttyUSB*` 会失败。所以建图/导航期间**不要**再启动
`rm_bringup`；确实需要「自瞄 + 导航」同时跑时，得去掉其中一套串口驱动。

> 补充：`build_mapping.sh` / `build_nav.sh` 里传的 `use_robot_state_pub:=True` 在当前
> `rm_sentry_reality_launch.py` 中**已不生效**（相关节点被注释掉了），实车 TF 由该 launch 内置的
> 两个 `robot_state_publisher` 无条件发布。

---

## 四、参数与文件位置

| 内容 | 路径 |
|---|---|
| 仿真参数 | `src/rm_sentry_nav/pb2025_nav_bringup/config/simulation/nav2_params.yaml` |
| 实车参数 | `src/rm_sentry_nav/pb2025_nav_bringup/config/reality/nav2_params.yaml` |
| 栅格地图（仿真） | `.../pb2025_nav_bringup/map/simulation/<world>.{pgm,yaml}` |
| 栅格地图（实车） | `.../pb2025_nav_bringup/map/reality/<world>.{pgm,yaml}` |
| 先验点云（仿真） | `.../pb2025_nav_bringup/pcd/simulation/<world>.pcd` |
| 仿真世界与机器人初始位姿 | `src/rm_sentry_nav/rmu_gazebo_simulator/rmu_gazebo_simulator/config/gz_world.yaml` |
| 仿真桥接话题 | `src/rm_sentry_nav/rmu_gazebo_simulator/rmu_gazebo_simulator/config/ros_gz_bridge.yaml` |
| rviz 配置 | `.../pb2025_nav_bringup/rviz/`（仿真 `12.rviz`、实车 `20260310.rviz`） |

### 换仿真世界

1. 改 `gz_world.yaml` 里的 `world`（可选：`rmul_2024` / `rmuc_2024` / `rmul_2025` / `rmuc_2025`）；
2. 重启 `run_sim.sh`；
3. `sim_nav.sh` 端用同名参数：`NAV_WORLD=<world> bash sim_nav.sh`。

### 常用 launch 参数（`rm_sentry_simulation_launch.py`）

| 参数 | 默认 | 说明 |
|---|---|---|
| `namespace` | `red_standard_robot1` | 机器人命名空间 |
| `world` | `rmuc_2025` | 世界/地图/点云名 |
| `slam` | `False` | 是否启用 SLAM |
| `mapping` | `False` | 建图模式（为 True 时不启动行为树） |
| `use_rviz` | `True` | 是否起 rviz |
| `use_composition` | `True` | 是否用组件容器（`nav2_container`） |
| `params_file` | `config/simulation/nav2_params.yaml` | 参数文件 |
| `use_sim_time` | `True` | 仿真时钟 |

---

## 五、调参速查

### 5.1 膨胀太大（路径绕远、到不了目标点）

改 `config/simulation/nav2_params.yaml`，**两处都要改**（局部 + 全局代价地图）：

| 位置 | 参数 | 当前值 |
|---|---|---|
| `local_costmap…inflation_layer` | `inflation_radius` / `cost_scaling_factor` | `0.7` / `4.0` |
| `global_costmap…inflation_layer` | `inflation_radius` / `cost_scaling_factor` | `0.7` / `4.0` |

- **`inflation_radius`（米）**：障碍物向外膨胀的半径，越小越好穿过窄通道；不要小于 `robot_radius`（同一文件里为 `0.3`）。
- **`cost_scaling_factor`**：代价指数衰减因子，**越大衰减越快、膨胀影响越"软"**（4.0 → 6.0~8.0 即可明显改善）。
- 建议起点：`inflation_radius: 0.5`、`cost_scaling_factor: 6.0`。

改完**不需要重新编译**，重启 `sim_nav.sh` 即可。

### 5.2 其他

- 局部/全局的障碍物来源范围：`intensity_voxel_layer` 段的 `obstacle_max_range`、`raytrace_max_range`。
- 地形分析的地面判定与无数据策略：`terrain_analysis` / `terrain_analysis_ext` 段（`noDataObstacle`、`vehicleHeight`、`disRatioZ` …）。

---

## 六、常见问题

| 现象 | 原因与处理 |
|---|---|
| `sim_nav.sh` 报 `⚠️ 没有检测到运行中的 Gazebo 仿真世界` | 先在另一个终端 `bash run_sim.sh` |
| `point_lio` 无输出、`gimbal_yaw_fake` / `odom` 帧不存在 | 仿真没在跑，或还没等 `point_lio` 收够 IMU（等 10~30 秒） |
| `Couldn't read PCD file: …/pcd/simulation/<world>.pcd` | 该世界的先验点云不存在。上游不把 pcd 放进仓库，需要自行下载放到 `pcd/simulation/<world>.pcd`。缺失时 `small_gicp` 会跳过重定位（导航仍可跑）。当前仓库已有 `lab / rmuc_2024 / rmuc_2025 / rmul_2024 / rmul_2025` 五份 |
| 世界里出现 `red_standard_robot1_0` | `run_sim.sh` 被启动了两次（会多出一套 bridge/TF）。先 Ctrl-C 旧的再重启 |
| Gazebo 一启动就 `Segmentation fault` / `Another item already exists with name: …light_bar_visual` | 已修（`rmoss_gz_plugins` 的灯条插件重建 visual 时重名）；若复现请重新编译 `rmoss_gz_plugins` |
| `symbol lookup error: … libpcl_io … libusb_set_option` | 海康 MVS SDK 自带旧 `libusb` 遮蔽系统库；`run_sim.sh` / `sim_nav.sh` / `build_*.sh` 里已用 `LD_PRELOAD` 处理 |
| `[RTPS_TRANSPORT_SHM Error] Failed init_port fastrtps_port…` | 上次异常退出的共享内存残留，可 `rm -f /dev/shm/fastrtps_*` 或重启 |
| rviz 里地图/点云显示异常、`GLSL link result: active samplers…` | 本机走软件渲染（OpenGL 3.3）导致，不影响导航本身 |

---

## 七、清理残留（换世界 / 调试卡住时）

```bash
pkill -f "ign gazebo"; pkill -f parameter_bridge; pkill -f robot_state_publisher
pkill -f pointlio_mapping; pkill -f nav2_container; pkill -f rviz2
pkill -f rmua19_robot_base; pkill -f ign_sim_pointcloud_tool
pkill -f terrainAnalysis; pkill -f small_gicp
rm -f /dev/shm/fastrtps_*
```
