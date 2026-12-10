# Z-Localization 部署与联调指南

适用项目为 `/home/whiteink/RM_PKA_Sentry_2027`，上游版本固定为 `76e126328b670adc92981d9b4900cc059a6f2343`。当前结论是接口层面可行，编译、录包回放和实车验收仍需执行。

先做 **A · 隔离回放**，验证 ZLIO 原生链路。再做 **B · 后端替换**，保留 Point-LIO、车体里程计和代价地图，只让新的后端接管 `map → odom`。若 B 无法取得与扫描可靠配对的传感器位姿，再评估完整替换前端。完整替换还需适配车体速度、局部 TF 和障碍物点云。

```mermaid
flowchart LR
    D["MID-360 与 IMU"] --> P["Point-LIO"]
    P --> L["loam_interface"]
    L -->|"lidar_odometry / registered_scan"| S["sensor_scan_generation"]
    S -->|"车体 odometry / 局部 TF / 扫描"| N["Nav2"]
    L --> G["small_gicp · 当前"]
    G -->|"map → odom"| N
    L -.->|"待验证扫描末端配对"| B["Z-Localization 后端 · B"]
    B -.->|"验收后独占 map → odom"| N
    M["Nav2 map_server"] -->|"二维栅格 /map"| N
    D -.->|"录包后在隔离域回放"| F["ZLIO 前端 · A"]
    F -->|"同步帧 / 高频预测 / 会话"| A["Z-Localization 后端 · A"]
```

现有链路可对照 [定位启动文件](../src/rm_sentry_nav/pb2025_nav_bringup/launch/localization_launch.py)、[实机参数](../src/rm_sentry_nav/pb2025_nav_bringup/config/reality/nav2_params.yaml)、[里程计与点云转换](../src/rm_sentry_nav/loam_interface/src/loam_interface.cpp) 和 [车体里程计](../src/rm_sentry_nav/sensor_scan_generation/src/sensor_scan_generation.cpp)。

## 1. 环境与隔离编译

以下命令在 Ubuntu 22.04 的 Bash 中执行。现有 WSL 已有 Humble、CMake 3.22、PCL 1.12、Eigen 3.4、yaml-cpp、nanoflann 和 oneTBB。系统 GTSAM 是 4.1.1。后端 CMake 接受 **4.2.x**，因此在用户目录单独安装 4.2，并用 `GTSAM_DIR` 选择。 [上游构建约束](https://github.com/mozihe/z-localization/blob/76e126328b670adc92981d9b4900cc059a6f2343/src/backend/CMakeLists.txt) · [GTSAM 4.2 发布页](https://github.com/borglab/gtsam/releases/tag/4.2)

```bash
sudo apt update
sudo apt install -y git build-essential cmake pkg-config \
  python3-colcon-common-extensions python3-rosdep python3-yaml \
  libboost-all-dev libeigen3-dev libpcl-dev libyaml-cpp-dev \
  libnanoflann-dev libtbb-dev libapr1-dev

export ZL_WS="$HOME/z_localization_ws"
export GTSAM_PREFIX="$HOME/.local/gtsam-4.2"
mkdir -p "$ZL_WS/src" "$ZL_WS/deps" "$ZL_WS/site"

git clone --depth 1 --branch 4.2 https://github.com/borglab/gtsam.git \
  "$ZL_WS/deps/gtsam"
cmake -S "$ZL_WS/deps/gtsam" -B "$ZL_WS/deps/gtsam-build" \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$GTSAM_PREFIX" \
  -DGTSAM_USE_SYSTEM_EIGEN=ON -DGTSAM_BUILD_TESTS=OFF \
  -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF -DGTSAM_BUILD_UNSTABLE=OFF
cmake --build "$ZL_WS/deps/gtsam-build" --parallel 2
cmake --install "$ZL_WS/deps/gtsam-build"
find "$GTSAM_PREFIX" -name GTSAMConfig.cmake -print

git clone https://github.com/mozihe/z-localization.git "$ZL_WS/src/z-localization"
git -C "$ZL_WS/src/z-localization" checkout --detach \
  76e126328b670adc92981d9b4900cc059a6f2343
```

### 复用现有 Livox 消息

两份源码的 `CustomMsg.msg` 和 `CustomPoint.msg` 已逐行核对一致。优先用当前导航已安装的 `livox_ros_driver2` 提供消息依赖，并从此次包发现中排除同名上游包。只有现有消息包不可用且需要自行构建上游驱动时，才按厂商指南准备 Livox-SDK2 后构建该包。即使用 `driver:=false`，ZLIO 的编译仍需要 Livox 消息。 [Livox-SDK2 安装说明](https://github.com/Livox-SDK/Livox-SDK2#2-installation)

```bash
source /opt/ros/humble/setup.bash
source /home/whiteink/RM_PKA_Sentry_2027/install/local_setup.bash
ros2 pkg prefix livox_ros_driver2
ros2 interface show livox_ros_driver2/msg/CustomMsg

cd "$ZL_WS"
GTSAM_CONFIG="$(find "$GTSAM_PREFIX" -name GTSAMConfig.cmake -print -quit)"
test -n "$GTSAM_CONFIG"
export GTSAM_DIR="$(dirname "$GTSAM_CONFIG")"
export LD_LIBRARY_PATH="$(dirname "$(dirname "$GTSAM_DIR")"):$LD_LIBRARY_PATH"

# 首次使用 rosdep 的机器先执行 sudo rosdep init，再执行 rosdep update
rosdep update
rosdep install --from-paths \
  src/z-localization/src/frontend src/z-localization/src/backend \
  src/z-localization/src/bringup src/z-localization/src/localization_interfaces \
  --ignore-src --rosdistro humble --skip-keys 'gtsam libgtsam-dev livox_ros_driver2' -y

CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --executor sequential \
  --packages-ignore livox_ros_driver2 \
  --packages-up-to bringup \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
               "-DGTSAM_DIR=$GTSAM_DIR"

source "$ZL_WS/install/local_setup.bash"
grep '^GTSAM_DIR:' "$ZL_WS/build/backend/CMakeCache.txt"
ros2 pkg executables frontend
ros2 pkg executables backend
ros2 launch bringup bringup.launch.py --show-args
ros2 launch backend backend.launch.py --show-args
ldd "$ZL_WS/install/backend/lib/backend/backend_node" | grep -E 'gtsam|not found'
```

每个联调终端按相同顺序加载 Humble、当前导航安装目录和定位 overlay，并为运行进程设置同一个 GTSAM 库路径。若 `ros2 pkg prefix livox_ros_driver2` 失败，先补齐当前消息包或按上游流程构建驱动。构建报错时优先看 CMakeCache 和 `ldd` 实际选中的路径；WSL 内存紧张时可把并行度降到 `1`。

## 2. 录包与地图准备

在当前实机的 ROS 域确认实际话题名和类型。下面是默认无命名空间的例子。若 `/livox/lidar` 存在多种类型，先用 `ros2 topic info -v` 和 `ros2 bag info` 确认记录的是 `CustomMsg`，或者记录到带有逐点时间的 `PointCloud2`。同时把 Point-LIO 输出录下来，供 B 复用同一份数据。

```bash
ros2 topic info -v /livox/lidar
ros2 topic info -v /livox/imu
ros2 topic info -v /registered_scan
ros2 topic info -v /lidar_odometry
ros2 topic echo /livox/imu --once --qos-reliability best_effort

ros2 bag record -o "$HOME/zlocal_run01" \
  /livox/lidar /livox/imu /lidar_odometry /registered_scan \
  /odometry /tf /tf_static
ros2 bag info "$HOME/zlocal_run01"
```

地图可以从同场地的导航 PCD 转换，也可以用 `mode:=mapping` 从 bag 建图，再调用 `/backend_node/save_map` 保存地图包。使用现有 PCD 时，从实机 launch 和部署参数追到当前实际加载的文件。上游 `build_pcd_map_bundle` 把全局 PCD 采样成关键帧地图包，里面应有 `keyframes.txt`、`clouds/` 和匹配的描述子文件。官方命令中的场地范围、采样 Z 和离地高度按本场地填写。采样 Z 是相对于地图原点的坐标，离地高度是相对于场地地面的标定值。 [上游建图和 PCD 转换命令](https://github.com/mozihe/z-localization/blob/76e126328b670adc92981d9b4900cc059a6f2343/README.md#从-bag-建图到先验定位)

Nav2 继续加载当前场地二维地图。用分散的固定地标确认两张图在 `map` 下的原点、方向和比例一致，再观察直走、转弯时局部障碍物层是否贴着全局静态层。给地图包记录源 PCD、描述子类型、安装高度、地图坐标约定和验证日期。

## 3. A · 在隔离 ROS 域回放

在 `$ZL_WS/site/zlio.yaml` 写一份后端覆盖配置。这里的继承路径相对该覆盖文件解析。正式比较前，按实车标定补上 `common.body` 外参，同时核对前端 `sensor.body_from_lidar`。

```yaml
extends: ../src/z-localization/config/backend.yaml
uwb:
  enabled: false
output:
  legacy:
    enabled: false
```

选一个确认未被现有进程使用的 ROS 域。下面两个终端都用 `73`，并加载第 1 节的运行环境。回放命令只放出传感器输入，避免 bag 内旧 TF 和里程计混入。

**终端 1 · 定位**

```bash
export ROS_DOMAIN_ID=73
export ZL_WS="$HOME/z_localization_ws"
export PRIOR_MAP="$ZL_WS/site/prior_bundle"
# 根据静止 IMU 模长选值，约 1 g 用 9.81，约 9.81 m/s² 用 1.0
export IMU_SCALE=9.81

ros2 launch bringup bringup.launch.py driver:=false \
  frontend_config:="$ZL_WS/src/z-localization/config/lio.yaml" \
  backend_config:="$ZL_WS/site/zlio.yaml" \
  mode:=localization prior_map:="$PRIOR_MAP" use_sim_time:=true \
  input_type:=livox lidar_topic:=/livox/lidar imu_topic:=/livox/imu \
  imu_acceleration_scale:="$IMU_SCALE" rviz:=false
```

**终端 2 · 回放**

```bash
export ROS_DOMAIN_ID=73
ros2 bag play "$HOME/zlocal_run01" --clock --topics /livox/lidar /livox/imu
```

输入若改为 `PointCloud2`，将 `input_type` 改为 `pointcloud2`，并按实际消息核对 `x/y/z`、逐点时间字段、单位与时间基准。实机使用 `use_sim_time:=false`。重复从头回放前重启定位进程，避免旧会话的时间和状态影响结果。 [前端输入参数](https://github.com/mozihe/z-localization/blob/76e126328b670adc92981d9b4900cc059a6f2343/src/frontend/docs/parameters.md) · [统一启动文件](https://github.com/mozihe/z-localization/blob/76e126328b670adc92981d9b4900cc059a6f2343/src/bringup/launch/bringup.launch.py)

| 启动参数 | 用途 |
| --- | --- |
| `frontend_config` / `backend_config` | 指定前端 YAML 和后端覆盖 YAML。只启动后端时，后端参数名是 `config_file`。 |
| `driver` / `input_type` | 是否启动上游驱动，以及 LiDAR 消息类型。回放与复用现有驱动均用 `driver:=false`。 |
| `mode` / `prior_map` | `mapping` 用于建图，`localization` 用于加载先验定位，`config` 按 YAML 配置。地图包使用绝对路径。 |
| `use_sim_time` / `rviz` | 回放时与 `--clock` 配合。测负载时可先关闭可视化。 |
| `wait_for_start` / `reset_mode` / `coordinated_reset` | 控制前端启动与重置，原生链先按上游默认值运行，再单独验证故障恢复。 |

## 4. B · 保留 Point-LIO，切换全局定位

### 输入映射

| 后端配置项 | 本项目候选值 | 切换前需要证明 |
| --- | --- | --- |
| `common.cloud_topic` | `/registered_scan` | 点云确实在 `odom` 中，时间戳对应扫描末端。 |
| `common.sync_odom_topic` | `/lidar_odometry`，或经单独适配输出的扫描末端话题 | 里程计位姿对应同一扫描的末端，`header.frame_id` 是 `odom`，`child_frame_id` 是约定的传感器坐标系。 |
| `common.odom_topic` | `/lidar_odometry` 的高频流，若实录验证通过 | 仍是同一原点下的传感器位姿。现有车体 `/odometry` 使用不同的子坐标系，需转换后才能用作该输入。 |
| `common.input_cloud_in_local_frame` | `false` | 后端会用配对里程计把 `odom` 系点云变回传感器系。 |
| `common.odom_cloud_sync.max_interval` | 上游缺省 `0.05` 秒 | 从 bag 统计每帧配对误差、缺帧和时间偏差后再设窗口。近似同步只解决配对，无法修正错误的时间基准。 |

Point-LIO 实机参数启用 `publish_odometry_without_downsample`，现有 `loam_interface` 独立接收并转发里程计和点云。开始时可把 `/lidar_odometry` 当候选做离线测量。如果无法稳定取到同一扫描末端位姿，应先在单独适配层按点云时间从同系的高频位姿插值，或使用前端明确输出的扫描末端结果。用急转弯段检验点云回到传感器系后的配准误差，再决定能否接管。 [Point-LIO 发布逻辑](../src/rm_sentry_nav/small_point_lio/src/small_point_lio/small_point_lio.cpp) · [后端同步参数](https://github.com/mozihe/z-localization/blob/76e126328b670adc92981d9b4900cc059a6f2343/src/backend/docs/parameters.md)

### 后端配置和启动

在 `$ZL_WS/site/legacy.yaml` 保存下面的覆盖模板。`/lidar_odometry` 在模板中以候选值出现。按上表确认后再使用，并按标定补齐 `common.body.rotation`、`common.body.offset` 和 `common.body.frame`。上游 YAML 中的车体标定来自作者样车。

```yaml
extends: ../src/z-localization/config/backend.yaml
common:
  frontend: legacy
  map_frame: map
  odom_frame: odom
  sensor_frame: livox_frame
  cloud_topic: /registered_scan
  sync_odom_topic: /lidar_odometry
  odom_topic: /lidar_odometry
  input_cloud_in_local_frame: false
uwb:
  enabled: false
output:
  legacy:
    enabled: false
```

先在隔离域启动后端，并用下方范围回放。`/tf`、`/tf_static` 和原始雷达话题不进入这次后端单测，以免混入旧的 `map → odom`。这一阶段可以看后端定位，完整车体 TF 和 Nav2 联调留到下一步。

```bash
ros2 launch backend backend.launch.py \
  config_file:="$ZL_WS/site/legacy.yaml" \
  mode:=localization prior_map:="$PRIOR_MAP" use_sim_time:=true rviz:=false

# 另开同一隔离域的终端
ros2 bag play "$HOME/zlocal_run01" --clock --topics /lidar_odometry /registered_scan
```

实机联调时，保留 `map_server`、Point-LIO、`loam_interface`、`sensor_scan_generation`、地形分析和导航节点。建议在后续实施中用独立联调 launch 或为现有定位启动文件增加明确的后端选择。当前 `localization_launch.py` 的独立进程和组件两条路径都需检查。切换前确认 small_gicp 与现有静态 TF 发布者均未发布 `map → odom`，再在导航所在 ROS 域启动后端，并设 `use_sim_time:=false`。`mapping:=true` 会切换到建图分支，该分支会发布静态 `map → odom`。

### TF、定位状态和联调命令

- `map → odom` 由当前选中的全局定位节点发布。`odom → base_footprint` 仍由现有车体链发布。保留已有 `base_link`、`base_link_fake` 和传感器外参。后端 `output.legacy.enabled: false` 会关闭兼容输出，其中包括额外的 `map → body`。
- Nav2 继续从车体 `/odometry` 取局部运动信息，从 `/map` 取二维地图，通过 TF 获取全局位姿。`/localization/odometry` 是 ZLIO 原生模式下的全局传感器里程计，不接到现有车体里程计输入。`/backend_node/localization_pose` 是带协方差的诊断和验收数据。
- 监控 `/backend_node/localization_state` 的 `pose_trusted` 和时间新鲜度。状态 `SUSPECT` 或 `LOST` 时可能仍有冻结的 TF。接入实机任务前，要在上层验证拒绝新任务、运行中停车以及可信定位恢复后的处理方式。 [后端状态说明](https://github.com/mozihe/z-localization/blob/76e126328b670adc92981d9b4900cc059a6f2343/src/backend/README.md)

```bash
ros2 topic info -v /registered_scan
ros2 topic hz /lidar_odometry
ros2 topic hz /registered_scan
ros2 topic echo /backend_node/localization_state \
  --qos-reliability reliable --qos-durability transient_local
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run tf2_ros tf2_echo map base_link_fake
ros2 run tf2_ros tf2_monitor map base_link_fake
```

实机查 `/tf`、`/tf_static` 的发布者时，结合每条消息的 `child_frame_id` 和 launch 中启用的节点判断归属。同一个 `/tf` 上可以有多个节点，验收的是 **每条关键 TF 边由唯一节点负责**。回放查询 TF 的工具也要使用仿真时钟。

## 5. 验收与回滚

| 阶段 | 检查项 |
| --- | --- |
| 编译 | □ 核对上游提交和 GTSAM 版本。□ CMakeCache 指向用户目录 4.2。□ `ldd` 无未找到的库。□ 两种 launch 都能列出参数。 |
| 录包 | □ 雷达与 IMU 各有正确的消息类型、时间戳和频率。□ 静止 IMU 模长与缩放相符。□ 原链路与新链路用同一录包作为基线。 |
| 地图 | □ 地图包完整。□ 描述子类型和参数对应。□ 二维、三维地图在多处固定地标对齐。□ 记录场地配置和外参版本。 |
| A 旁路 | □ 隔离域内无旧定位 TF。□ 定位能够初始化并恢复。□ 对比直线、急转、动态遮挡片段。□ 记录定位输出频率、延迟、位姿偏差、CPU 和内存峰值。 |
| B 后端 | □ 统计扫描与位姿时间差、掉配率和连续丢帧。□ 验证 `odom` 系点云回到传感器系的结果。□ 在目标主机完成与当前链相同场景的性能比较。 |
| Nav2 | □ `map → odom` 唯一发布，整棵 TF 连通。□ 全局与局部障碍层在直行和转弯中对齐。□ 短途目标能执行，停车、定位丢失和恢复符合预期。 |
| 回滚演练 | □ 保存原启动命令、参数和地图路径。□ 停车后停止新后端。□ 用原启动方式恢复 small_gicp。□ 检查 TF、二维地图和车体里程计，再恢复导航任务。 |

通过标准以同一台机器、同一录包和原链路基线为依据。至少记录扫描配对误差和丢帧率、全局定位延迟与 TF 查询失败率、场地地标对齐误差、重定位成功率以及 CPU 和内存峰值。把对应场景和接受阈值记录下来，再决定是否把 B 切入日常使用。
