# 机器人定位入门｜从「我在哪」到 Point-LIO

## 1. 先想象机器人从走廊拐进房间

你从楼梯口出发，向前走约 5 米，再右转。光凭走过的距离和方向，你可以估计自己相对楼梯口走到了哪里。如果再把门口、墙角和手里的平面图对上，你就能确认自己在地图上的哪个房间。

机器人定位也在回答这两个问题：

| 问题 | 对应的概念 |
|---|---|
| 从出发到现在，我走了多远、转了多少？ | **局部里程计**，重视运动估计的连续性。 |
| 我现在在整张场地图上的哪里、朝哪边？ | **全局定位**，重视与已有地图对齐。 |

**位姿**就是位置和朝向。对平面上的导航，可以先把它理解成地图上的一个点和一支箭头。Point-LIO 内部还要估计三维姿态，因为雷达可能随底盘颠簸、倾斜，三维点的位置也会跟着变化。

## 2. LiDAR 和 IMU 各能看到什么？

| 传感器 | 能提供的信息 | 单独使用时的局限 |
|---|---|---|
| **LiDAR（激光雷达）** | 测量周围物体的距离。一批测量变成墙、柱子、地面等表面的三维点，合起来叫**点云**。 | 沿着一面光滑长墙平移时，前后扫到的墙很像，很难仅凭这面墙判断走了多远。 |
| **IMU（惯性测量单元）** | 高频测量角速度和加速度相关信号。比如右转时，角速度会随转动发生变化。 | 用读数一直推算位置和朝向，小误差会累积成**漂移**。加速度读数的解释也和重力、安装方向有关。 |

把两者结合起来，就是 **LIO（激光惯性里程计）**。可以先记成「用运动模型和 IMU 跟上移动，用激光看到的环境几何修正估计」。Point-LIO 是实现 LIO 的一种算法。

## 3. Point-LIO 怎么知道自己动了？

假设车正在右转，雷达先扫到左侧墙，再扫到门边。这些点是在不同时间采到的。若把它们都当成同一时刻采集，转弯时拼出来的墙就可能变形或重影。

理解这个过程，可以抓住三步：

1. **先估计车怎么动。** 根据已有位姿、运动模型和 IMU 读数，估计点被扫到时机器人处于什么姿态。
2. **再用环境纠偏。** 把新扫到的点摆进已积累的点云里。假设一个点应该落在墙面上，却离墙面有一段距离，算法就用这种偏差来修正位姿。很多点一起提供约束。
3. **继续输出并积累。** 输出连续的位姿和配准点云，供后续处理。这里的**配准**可以先理解成「换到同一个坐标系后，让相同的墙面尽量对上」。

Point-LIO 的特点是可以按激光点的采样时间推进更新。第一遍先记住**一帧点云里的点有各自的采样时间**。这也解释了为什么时间对不齐时，静止画面可能还行，一转弯就容易暴露问题。

## 4. 有了 Point-LIO，为什么还要全局定位？

Point-LIO 在机器人走动时积累用于匹配的点云，并给出相对局部起点的运动估计。开机时人在场地哪个角落，需要再把当前看到的环境和**事先保存的场地点云地图**对齐。你的工程在默认定位模式下，用 `small_gicp_relocalization` 做这件事。这样，导航既有连续的运动估计，也能知道小车在场地图上的位置。

ROS 2 用 **TF** 表示坐标系之间的关系。先认识这三个名字：

| 坐标系 | 可以怎样理解 |
|---|---|
| `map` | 整张场地图的坐标系。导航目标可以用它表示。 |
| `odom` | 局部里程计的坐标系。运动估计应尽量连续，长时间运行可能漂移。 |
| `base_footprint` | 跟着车走的底盘坐标系，可先把它理解成车在地面上的位置和朝向。 |

~~~mermaid
flowchart LR
    A["map<br/>场地地图"] -->|"全局定位给出 map → odom"| B["odom<br/>局部里程计"]
    B -->|"里程计链路给出 odom → base_footprint"| C["base_footprint<br/>机器人底盘"]
~~~

两个变换接起来，就能算出车在地图上的位置。举个只看一条直线的例子：局部里程计说车相对起点走了 5 米，全局定位发现这个局部起点在地图的第 10 米，于是车位于地图的第 15 米。实际的 TF 还要处理旋转。

如果你在 RViz 把固定坐标系切成 `odom`，重点观察局部轨迹和点云是否连续。切到 `map`，重点观察车和点云是否贴合场地图。全局定位修正了 `map → odom` 时，画面可能在 `map` 下整体挪一下。这两种视角可以帮助你区分局部估计和全局对齐的问题。

图对应默认定位模式。实际运行时的 TF 发布者、话题命名空间和频率需在实机或仿真中核对。

## 5. 先认清定位链上的包

第 4 节讲的两个问题，在工程里分别由 **Point-LIO 估计局部运动**、**small GICP 把局部结果对到场地图**。两者之间还有两个适配包，负责让点云、里程计和 TF 在 ROS 2 里按同一套约定工作。

### 5.1 实机和仿真怎样汇合

~~~mermaid
flowchart TD
    R["实机 MID-360"] --> D["livox_ros_driver2"]
    G["Gazebo"] --> B["ros_gz_bridge"]
    D -->|"livox/lidar · CustomMsg"| P["point_lio<br/>估计局部运动"]
    D -->|"livox/imu"| P
    B -->|"livox/lidar · PointCloud2"| C["ign_sim_pointcloud_tool"]
    C -->|"velodyne_points"| P
    B -->|"livox/imu"| P
    P -->|"aft_mapped_to_init + cloud_registered"| L["loam_interface<br/>统一到 odom"]
    L -->|"lidar_odometry + registered_scan"| S["sensor_scan_generation<br/>同步点云与位姿"]
    L -->|"registered_scan"| M["small_gicp_relocalization<br/>与先验点云对齐"]
    C0["场地 PCD"] --> M
    S -->|"odom → base_footprint"| T["导航使用的 TF"]
    M -->|"map → odom"| T
~~~

图以当前脚本默认的定位模式为准。话题实际命名空间、消息频率、TF 发布状态和使用的安装版本需要在实机或仿真运行时确认。

| 包 | 输入和输出 | 阅读时抓住什么 |
|---|---|---|
| `pb2025_nav_bringup` | 按启动入口选 YAML、地图、传感器和节点。 | 某个参数改了却没变化，先查启动时传的是哪个文件。 |
| `livox_ros_driver2` | 实机 MID-360 → `livox/lidar` 和 `livox/imu`。 | 保留测量的采样时间。雷达包的 `header.stamp` 是基准，`offset_time` 是逐点偏移。 |
| `rmu_gazebo_simulator` / `ign_sim_pointcloud_tool` | 仿真传感器经桥接得到点云和 IMU，再把点云转成 `velodyne_points`。 | 转换器按垂直角补 `ring`，按点索引补 `time`。 |
| `point_lio` | 点云 + IMU → `aft_mapped_to_init`、`cloud_registered`。 | 估计局部位姿，并把点摆到共同的局部坐标中。 |
| `loam_interface` | 上面两个话题 → `lidar_odometry`、`registered_scan`。 | 用安装 TF 统一点云和位姿的参考坐标。 |
| `sensor_scan_generation` | `lidar_odometry` + `registered_scan` → `odometry`、`sensor_scan` 和底盘 TF。 | 用接近同一时刻的点云和里程计，算出底盘位姿及传感器视角的点云。 |
| `small_gicp_relocalization` | `registered_scan` + 先验 PCD + 可选的 `initialpose` → `map → odom`。 | 把已经在 `odom` 中表达的点云对齐到场地图。 |

[驱动打包逐点时间](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/livox_ros_driver2/src/lddc.cpp:358>) [Gazebo 桥接](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/rmu_gazebo_simulator/rmu_gazebo_simulator/config/ros_gz_bridge.yaml:27>) [点云转换器](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/ign_sim_pointcloud_tool/src/point_cloud_converter.cpp:48>) [Point-LIO 输出话题](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/point_lio/src/laserMapping.cpp:382>) [loam_interface](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/loam_interface/src/loam_interface.cpp:46>) [sensor_scan_generation](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/sensor_scan_generation/src/sensor_scan_generation.cpp:39>) [GICP 节点参数及构造](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/small_gicp_relocalization/src/small_gicp_relocalization.cpp:31>)

### 5.2 哪套配置会生效

- **实机**运行 `bash build_nav.sh`。脚本调用 `rm_sentry_reality_launch.py`，传入 `slam:=False`，完整导航默认加载 `config/reality/nav2_params.yaml`。
- **仿真**先运行 `bash run_sim.sh`，再运行 `bash sim_nav.sh`。导航入口是 `rm_sentry_simulation_launch.py`，默认加载 `config/simulation/nav2_params.yaml`。仿真世界和导航地图需要对应，导航脚本的 `NAV_WORLD` 选择地图名称。
- 通用 `bringup_launch.py` 用 `mapping` 选择建图入口或定位入口。这里只追默认定位链。完整导航的 Point-LIO 参数来自对应的 Nav2 YAML，单独启动包内的 `point_lio.launch.py` 才按该入口的默认值读 `mid360.yaml`。

这里还有三份容易混淆的「地图」。**Point-LIO 的 iVox** 是运行中用于近邻匹配的点云索引，当前两套 YAML 的 `prior_pcd.enable` 都是 `false`。**small GICP 的先验 PCD** 是为全局配准加载的三维场地图。**Nav2 Map Server 的栅格地图**由地图 YAML 指向图像，用于规划和代价地图。即使两种场地图都能加载，坐标原点、方向或场景版本没对齐，RViz 里仍会看到整体错位。

[实机脚本](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/build_nav.sh:51>) [仿真导航脚本](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/sim_nav.sh:45>) [实机入口](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/pb2025_nav_bringup/launch/rm_sentry_reality_launch.py:113>) [仿真入口](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/pb2025_nav_bringup/launch/rm_sentry_simulation_launch.py:111>) [定位与建图分支](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/pb2025_nav_bringup/launch/bringup_launch.py:143>) [定位节点启动](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/pb2025_nav_bringup/launch/localization_launch.py:123>) [Point-LIO 独立入口](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/point_lio/launch/point_lio.launch.py:35>)

## 6. Point-LIO 代码怎么读

### 6.1 从一帧雷达消息追到每个点的时刻

1. **接收并预处理。** `li_initialization.cpp` 的两种点云回调分别处理 Livox 自定义消息和通用 `PointCloud2`。实机 `avia_handler()` 把 `offset_time` 从纳秒换成毫秒。仿真走 `velodyne_handler()`，根据 `timestamp_unit` 把 `time` 换成毫秒。两边都把偏移存在点类型的 `curvature` 字段中。在这里，这个字段存的是时间。
2. **等 IMU 覆盖到扫描末尾。** `sync_packages()` 用点云起始时刻加上最大点偏移，得到扫描末尾，再检查最新 IMU 是否已到这个时刻。这解释了为什么两个话题即使都在发布，Point-LIO 也可能一直等数据。
3. **按时间推进。** `laserMapping.cpp` 对降采样后的点按时间排序，把采样时刻相同的点分组。每组的绝对时刻是「点云起始时刻 + 毫秒偏移 ÷ 1000」。例如偏移 `25 ms` 对应包头之后 `0.025 s`。

[时间单位换算](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/point_lio/src/preprocess.cpp:50>) [Livox 逐点时间](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/point_lio/src/preprocess.cpp:349>) [仿真使用的 Velodyne 预处理](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/point_lio/src/preprocess.cpp:454>) [同步函数](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/point_lio/src/li_initialization.cpp:182>) [时间排序与分组](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/point_lio/src/laserMapping.cpp:473>)

### 6.2 滤波器在修正什么

| 步骤 | 从代码里看什么 | 可以怎样理解 |
|---|---|---|
| 初始化 | 主循环里的 IMU 初始化、重力对齐和 `init_map_size` 分支。 | 先建立起始姿态和用于匹配的第一批地图点。启动时保持静止，便于观察初始化是否正常。 |
| 预测 | 主循环的 `kf_output.predict()`。 | 根据运动模型和经过的时间，把位置、速度和姿态推进到下一时刻。 |
| IMU 更新 | `h_model_IMU_output()` 和 `update_iterated_dyn_share_IMU()`。 | 当前两套配置都用 `use_imu_as_input: false`。运动模型负责预测，IMU 读数作为观测，修正角速度、加速度及与它们相关的状态。开启饱和检查时，达到阈值的轴会被屏蔽。 |
| 激光更新 | `h_model_output()` 和 `update_iterated_dyn_share_modified()`。 | 把新点从激光坐标转到 IMU，再转到局部世界坐标。在 iVox 里找近邻拟合平面，让落在墙外或墙内的点尽量回到墙面上。迭代更新会重新利用修正后的位姿计算匹配误差。 |
| 更新地图和发布 | `MapIncremental()`、`publish_odometry()`、`publish_frame_world()`。 | 符合条件的点补入局部地图。当前配置允许成功更新的点组发布里程计，配准点云仍在批次末发布，所以两种消息频率可以不同。 |

点到平面误差可以写成 `r = n · p + d`。其中 `p` 是刚投到地图里的点，`n` 是墙面的单位法向，`d` 决定墙的位置。残差接近零，表示这个点靠近墙。沿着长墙移动时，法向距离几乎不变，所以还需要门框、墙角等不同方向的几何约束。滤波器用观测权重综合这些约束。

[Point-LIO 初始化](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/point_lio/src/laserMapping.cpp:487>) [预测及两种观测更新](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/point_lio/src/laserMapping.cpp:617>) [激光点到平面模型](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/point_lio/src/Estimator.cpp:218>) [IMU 观测模型](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/point_lio/src/Estimator.cpp:324>) [iVox 增量更新](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/point_lio/src/laserMapping.cpp:130>) [发布与地图更新](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/point_lio/src/laserMapping.cpp:965>)

### 6.3 两个接口包怎么接起来

**`loam_interface` 做坐标变换。** `odometryCallback()` 初次用里程计时间戳查 `base_frame` 到 `lidar_frame` 的 TF，缓存这个变换。它把该变换左乘到 Point-LIO 的位姿上，并在 `pointCloudCallback()` 里用同一变换处理点坐标。这样，`lidar_odometry` 表示 `odom` 下的雷达位姿，`registered_scan` 的点坐标也用 `odom` 表示。比如雷达有倾角，坐标变换会转动点云里的每个点，单改 `frame_id` 做不到这一点。

**`sensor_scan_generation` 做近似时间同步。** `ApproximateTime` 将两条输入按时间戳配对。回调用点云时刻查雷达到底盘的 TF，拼出 `odom → base_footprint`。它还发布 `odometry`，其中 `child_frame_id` 取 `robot_base_frame`，速度由前后位姿及时间差估算。同一批点云乘雷达位姿的逆变换后，以 `lidar_frame` 发布为 `sensor_scan`。如果两条输入都有消息却始终没有输出，先看时间戳是否能配上。如果出现查 TF 的警告，代码会返回单位变换用于后续计算，因此看到输出仍要核对坐标。

| 参数 | 实机 | 仿真 | 看哪里 |
|---|---|---|---|
| `loam_interface.state_estimation_topic` / `registered_scan_topic` | `aft_mapped_to_init` / `cloud_registered` | 同实机 | Point-LIO 输出的两个入口。 |
| 两个接口包的 `lidar_frame` | `livox_frame` | `front_mid360` | 与各自机器人模型的 TF 对应。 |
| `base_frame` | `base_footprint` | 同实机 | 底盘动态 TF 的子坐标系。 |
| `sensor_scan_generation.robot_base_frame` | `base_link` | `gimbal_yaw` | 决定导航里程计报告的是哪个坐标系的位姿。 |

[坐标变换回调](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/loam_interface/src/loam_interface.cpp:55>) [同步后的处理](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/sensor_scan_generation/src/sensor_scan_generation.cpp:63>) [ApproximateTime 声明](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/sensor_scan_generation/include/sensor_scan_generation/sensor_scan_generation.hpp:72>) [底盘里程计及速度计算](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/sensor_scan_generation/src/sensor_scan_generation.cpp:116>) [实机参数](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/pb2025_nav_bringup/config/reality/nav2_params.yaml:13>) [仿真参数](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/pb2025_nav_bringup/config/simulation/nav2_params.yaml:9>) [实机雷达安装 TF](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/pb2025_nav_bringup/urdf/pka_sentry.urdf.xacro:53>)

## 7. 全局定位的 GICP 怎样把地图对齐

想象把当前扫描到的墙和柱子画在一张透明纸上，把先验地图放下面。先把两张纸摆得大致重合，再迭代找对应点、微调平移和旋转。普通 ICP 可以从点到点距离理解。**GICP** 同时利用两边点附近的几何形状。比如墙面上的点沿墙有许多相似位置，垂直于墙的误差通常更能说明两张纸没对齐。代码用近邻点估计局部协方差，表达这种方向差异。这里的点协方差用于匹配。节点对外输出的是 TF，输入的 `PoseWithCovarianceStamped` 在回调里只取位姿。

1. **加载目标地图。** `loadGlobalMap()` 读取 PCD，并用 `base_frame` 到配置的 `lidar_frame` 的 TF 转换点云。构造函数对目标点云做体素下采样、估计协方差、建 KD-tree，方便后续查近邻。PCD 加载失败会跳过配准，安装 TF 查不到时加载过程会重试。
2. **积累来源点云。** `registeredPcdCallback()` 接收已经位于 `odom` 的 `registered_scan`，保存扫描时间并积累点云。每轮配准前对积累点云下采样、估计协方差。
3. **从上一轮结果开始对齐。** `performRegistration()` 把上轮变换作为初始猜测。只有库返回 `converged` 才将结果写入当前变换，失败时沿用旧值。由于来源在 `odom`、目标对应 `map`，配准结果用于 `map → odom`。相似走廊也可能收敛到错误位置，因此还要在 RViz 核对墙角等有辨识度的结构。
4. **持续发布 TF。** 两个墙钟定时器分别每 `500 ms` 尝试配准、每 `50 ms` 广播当前变换，标称是 **2 Hz 配准、20 Hz 广播**。广播时间戳取最近扫描时间加 `0.1 s`。因此有 TF 并不能证明已匹配成功，仿真暂停或输入断掉时也要看扫描时间是否继续更新。
5. **从 RViz 给初值。** `initialPoseCallback()` 读取 `initialpose` 的位置与朝向，再用 TF 换算成 `map → odom` 初值。地图一开始差了半个场地或朝反方向时，先给个接近真实位置和方向的初值。

[注册和广播定时器](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/small_gicp_relocalization/src/small_gicp_relocalization.cpp:100>) [PCD 加载和安装 TF](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/small_gicp_relocalization/src/small_gicp_relocalization.cpp:109>) [GICP 配准和收敛分支](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/small_gicp_relocalization/src/small_gicp_relocalization.cpp:181>) [全局 TF 的发布](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/small_gicp_relocalization/src/small_gicp_relocalization.cpp:195>) [初始位姿处理](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/small_gicp_relocalization/src/small_gicp_relocalization.cpp:221>) [Generalized-ICP 原论文](https://www.roboticsproceedings.org/rss05/p21.html)

## 8. 参数怎么调

下面是仓库 YAML 的值。运行时先确认节点名、实际参数和启动使用的安装文件。建议先确认输入和时间，再看安装关系，最后才比较采样、匹配和滤波。

### 8.1 传感器、时间和外参

| 参数 | 实机 / 仿真 | 作用与检查方法 |
|---|---|---|
| `common.lid_topic`、`common.imu_topic` | `livox/lidar`、`livox/imu` / `velodyne_points`、`livox/imu` | 确认话题和消息类型匹配。实机驱动 YAML 的 `publish_freq` 为 `20 Hz`，仿真与实机实际频率均以测量为准。 |
| `preprocess.lidar_type`、`scan_line` | 实机 `1 / 4`，仿真 `2 / 32` | 选择 Livox 或 Velodyne 预处理分支，以及允许的扫描线数。仿真还看转换器的 `n_scan: 32` 和垂直角范围。 |
| `preprocess.timestamp_unit` | `3 / 2` | 对带时间字段的通用点云，枚举 `0/1/2/3` 对应秒/毫秒/微秒/纳秒。Livox 的 `offset_time` 在专用分支直接按纳秒换算。 |
| `use_sim_time` | 实机关闭，仿真开启 | 仿真检查 `/clock`、消息时间戳及 TF 时间是否同一基准。 |
| `mapping.acc_norm` | `1.0 / 9.81` | 代码用 `9.81 / acc_norm` 缩放加速度。确认静止时读数模长接近配置假设，再判断轴向。 |
| `mapping.gravity`、`gravity_init` | 实机 `[0,-6.934,-6.934]`，仿真 `[0,0,-9.81]` | 与重力方向和初始状态有关，实机的向量体现安装姿态；静止初始化也用到采集的加速度。 |
| `mapping.extrinsic_R/T`、`extrinsic_est_en` | 两边的旋转为单位阵，实机平移 `[-0.011,-0.02329,0.04412] m`，仿真为零，在线估计均关闭 | 这是激光到 IMU 的外参。另一个独立关系是 URDF 中雷达到机器人底盘的安装 TF。 |
| `check_satu`、`mapping.satu_acc/gyro` | 检查均开启，加速度阈值 `4 / 30`，陀螺阈值均 `35` | 当前代码用各轴原始读数的绝对值与阈值的 99% 比较。调之前先核对传感器量程和输入单位。 |

**仿真时间有一处值得验证。** 转换器用 `0.1 × (点索引 % horizon_scan) / horizon_scan` 生成 `time`，看起来意图覆盖约 `0.1 s`。仿真 YAML 当前按微秒读入。如果录包确认转换器填的是秒，两者相差一百万倍。先核对生效 YAML、消息发布者和逐点字段，再在同一段仿真数据上对比现值 `2` 与秒对应的 `0`。这属于静态阅读发现的疑点。

**时钟偏移参数有一处实现差异。** `common.time_diff_lidar_to_imu` 被读取到 `time_diff_lidar_to_imu`。当前仓库的 `imu_cbk()` 用的是另外两个偏移变量，没找到该参数赋值给它们的路径。出现不同步时，先测时间差，再确认正在运行的版本是否接通了这个参数。

[实机参数](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/pb2025_nav_bringup/config/reality/nav2_params.yaml:13>) [仿真参数](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/pb2025_nav_bringup/config/simulation/nav2_params.yaml:9>) [仿真逐点时间的构造](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/ign_sim_pointcloud_tool/src/point_cloud_converter.cpp:75>) [时间单位换算](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/point_lio/src/preprocess.cpp:50>) [时间偏移参数读取](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/point_lio/src/parameters.cpp:105>) [IMU 回调](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/point_lio/src/li_initialization.cpp:153>)

### 8.2 Point-LIO 的采样、地图和匹配

| 参数 | 实机 / 仿真 | 增大它通常会怎样 |
|---|---|---|
| `point_filter_num` | `8 / 8` | 在预处理中更稀疏地取点，降低负载，也可能漏掉细小结构。 |
| `preprocess.blind` | `0.5 / 0.5 m` | 忽略更大范围的近距离点。先确认被滤掉的是车身近点还是有用的障碍几何。 |
| `filter_size_surf` | `0.5 / 0.5 m` | 开启 `space_down_sample` 时，当前扫描的体素更大，匹配点更少。 |
| `filter_size_map` | `0.5 / 0.5 m` | 地图增量插点使用的空间尺度变粗，可能减少地图冗余，也可能损失几何细节。 |
| `mapping.ivox_grid_resolution`、`ivox_nearby_type` | `0.5 m`、`18`，两侧相同 | 前者影响 iVox 的网格大小，后者控制搜哪些邻格。它们会改变近邻集合，改后要看有效匹配与耗时。 |
| `mapping.plane_thr` | `0.1 / 0.1` | 拟合平面允许的点到平面误差更大，会接受更不平的近邻。 |
| `mapping.match_s` | `81 / 81` | 当前判据是 `p_norm > match_s × pd²`，增大后会筛掉更多偏差较大的匹配。 |
| `mapping.lidar_meas_cov` | `0.01 / 0.001` | 增大意味着滤波相对降低点云观测的权重。先排除时间、外参与匹配错误。 |
| `mapping.imu_meas_acc_cov`、`imu_meas_omg_cov` | 均为 `0.1` | 增大意味着相对降低 IMU 观测权重。`acc_cov_output`、`gyr_cov_output` 是当前分支过程噪声相关项，两组参数作用位置不同。 |
| `odometry.publish_odometry_without_downsample` | 两边均开启 | 影响里程计是在成功更新的点组后发，还是在批次末发。比较 CPU 和消息频率时可以单独观察它。 |

[实机参数](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/pb2025_nav_bringup/config/reality/nav2_params.yaml:13>) [仿真参数](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/pb2025_nav_bringup/config/simulation/nav2_params.yaml:9>) [Point-LIO 参数声明](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/point_lio/src/parameters.cpp:54>) [激光点到平面模型](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/point_lio/src/Estimator.cpp:218>) [iVox 增量更新](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/point_lio/src/laserMapping.cpp:130>)

### 8.3 small GICP 的参数

以下主要参数在实机和仿真 YAML 中相同。最先确认的是地图文件、初值和坐标关系。

| 参数 | 当前值 | 作用 |
|---|---|---|
| `prior_pcd_file` | 启动文件传入 | 决定目标 PCD。检查文件是否真的加载，以及与导航栅格地图是否同场地、同原点和朝向。 |
| `init_pose` | `[0,0,0,0,0,0]` | 给缓存的配准变换初始化，依次是平移和欧拉角。车在地图上的实际位置可以通过 RViz 的 `initialpose` 换算进入。 |
| `input_cloud_topic` | `registered_scan` | 代码直接积累输入点坐标。切换输入时先确认点云实际处于 `odom` 并且内容适合与 PCD 配准。 |
| `global_leaf_size` / `registered_leaf_size` | `0.1 / 0.05 m` | 目标地图/来源点云的体素。越大点越少，计算可能更快，也可能丢掉有用的边角。 |
| `max_dist_sq` | `10.0 m²` | 对应点距离的平方上限，约等于距离 `3.16 m`。大门限能容纳较大的初始误差，也可能接纳错误对应。门限很小时容易找不到足够对应点。 |
| `num_neighbors` / `num_threads` | `20 / 4` | 前者控制协方差估计用的近邻数，后者控制配准的并行计算。比较线程数时看实际每轮耗时。 |
| `lidar_frame` / `robot_base_frame` | 目标地图转换用的雷达帧两边均为 `front_mid360`。实机机器人帧为 `base_link`，仿真为 `gimbal_yaw`。 | 影响 PCD 变换和接收初始位姿后的换算。实机模型当前定义了 `front_mid360` 和 `livox_frame`，两者安装变换一致。 |

两套 YAML 还写了 `use_ndt`、`error_threshold`、`skip_step` 和 `debug`。当前节点构造函数没有声明或读取这些字段，配准对象明确使用 `GICPFactor`，是否接收新变换取决于 `result.converged`。改这几个遗留字段不会改变这段配准逻辑。

[实机全局定位参数](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/pb2025_nav_bringup/config/reality/nav2_params.yaml:166>) [仿真全局定位参数](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/pb2025_nav_bringup/config/simulation/nav2_params.yaml:163>) [GICP 节点参数及构造](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/small_gicp_relocalization/src/small_gicp_relocalization.cpp:31>) [GICP 配准和收敛分支](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/small_gicp_relocalization/src/small_gicp_relocalization.cpp:181>) [实机雷达安装 TF](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/pb2025_nav_bringup/urdf/pka_sentry.urdf.xacro:53>)

## 9. 做一轮能区分问题的观察

实机和仿真各用一段「静止 → 直行 → 慢转弯」。在 RViz 先固定到 `odom` 看 `registered_scan` 和轨迹，再切到 `map` 看扫描、场地 PCD 和二维地图是否对齐。实际话题带命名空间时，把命令中的示例名称换成 `ros2 topic list -t` 显示的全名。

~~~bash
ros2 node list
ros2 topic list -t
ros2 param dump /point_lio
ros2 param dump /small_gicp_relocalization

# 实机看 /livox/lidar，仿真看 /velodyne_points 和 /clock
ros2 topic hz /registered_scan
ros2 topic hz /lidar_odometry
ros2 topic hz /odometry
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run tf2_ros tf2_echo map odom
~~~

| 观察结果 | 顺着哪条线查 |
|---|---|
| 输入在更新，`cloud_registered` 不更新 | 查点时间单位、IMU 是否覆盖扫描末尾、是否完成初始化。 |
| `registered_scan` 有，`odometry` 或底盘 TF 没有 | 查 `lidar_odometry`、消息配对及雷达到底盘的 TF。 |
| `odom` 下转弯时墙面重影 | 优先核对点时间、IMU 同步和外参。 |
| `odom` 下正常，`map` 下整体挪动或错位 | 查 GICP 的 PCD、初值和 `map → odom`；如果 PCD 对得上而栅格仍偏，再查栅格地图的原点、方向和版本。 |
| 轨迹和两种地图都对，代价地图显示不同 | 当前局部代价地图用 `odom`、主要观测 `terrain_map`，全局用 `map`、主要观测 `terrain_map_ext`。比较共同的 RViz 固定坐标系、障碍输入和更新节奏。 |

调参时保持路线或录包相同，每次只改变一个参数，记录点云是否重影、轨迹是否跳变和处理耗时。源码只能说明配置与代码的关系。本页的实机、仿真表现及频率仍需运行验证。

[仿真局部代价地图配置](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/pb2025_nav_bringup/config/simulation/nav2_params.yaml:528>) [仿真全局代价地图配置](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/pb2025_nav_bringup/config/simulation/nav2_params.yaml:590>) [局部地形地图输入输出](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/terrain_analysis/src/terrainAnalysis.cpp:255>) [扩展地形地图输入输出](<//wsl.localhost/Ubuntu-22.04/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/terrain_analysis_ext/src/terrainAnalysisExt.cpp:217>)

## 10. 论文、概念和开源项目的阅读顺序

1. **先查概念。** 看 REP-105 的 `map` 和 `odom` 定义，再看 Nav2 的 TF 介绍。对照第 5 节，找出两个动态变换各由谁发布。 [ROS REP-105](https://www.ros.org/reps/rep-0105.html) · [Nav2 TF 指南](https://docs.nav2.org/rolling/configuration_and_development/first_time_robot_setup_guide/transformation/setup_transforms/)
2. **再学局部里程计。** 先看 Point-LIO 演示，再读论文的系统概览和更新流程。边读边对照第 6 节的 `predict`、IMU 更新和激光更新。论文的性能数据来自其试验条件，工程里的频率要单独测。 [作者演示](https://www.youtube.com/watch?v=oS83xUs42Uw) · [Point-LIO 论文](https://doi.org/10.1002/aisy.202200459) · [Point-LIO 官方实现](https://github.com/hku-mars/Point-LIO)
3. **再学全局点云配准。** 先弄清 ICP 怎样反复找对应点和更新变换，再读 GICP 怎样利用局部几何。阅读 small_gicp 的示例时，找 source、target 和 initial guess 分别对应本工程的什么。 [Generalized-ICP 论文](https://www.roboticsproceedings.org/rss05/p21.html) · [small_gicp 库与示例](https://github.com/koide3/small_gicp)
4. **想深入再看两个对照。** IKFoM 适合查迭代滤波怎样在旋转空间更新状态。FAST-LIO2 适合对照直接点云匹配和局部地图数据结构。 [IKFoM](https://github.com/hku-mars/IKFoM) · [FAST-LIO2 论文](https://arxiv.org/abs/2107.06829) · [FAST_LIO 源码](https://github.com/hku-mars/FAST_LIO)
5. **回到 ROS 2 工程。** 对照北极熊开源导航栈的 bringup 和接口包，再回看本仓库自己的脚本、参数和坐标系。 [北极熊 pb2025_sentry_nav](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav)

读完可以做一个自测。**如果车在 `odom` 中走得很顺，但整片点云在 `map` 中和已知场地偏了半米，你会先追哪条话题、哪段 TF、哪个包？** 再反过来想，为什么实机转弯时出现的墙面重影，要先从每个点的采样时间查起。
