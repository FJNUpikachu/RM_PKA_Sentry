# 从 ICP 到重定位：Point-LIO 与 small_gicp 学习指南

想象机器人沿墙走了几米。Point-LIO 根据雷达和 IMU 估计每一段运动，能连续告诉你它走了多远。运行一阵后，连起来的轨迹可能相对场地地图偏了一点。此时把机器人刚看到的墙、柱子与预先保存的三维地图对齐，就能估计这份偏差。前者负责 **连续的局部里程计**，后者负责 **相对既有地图的校正**。

本文按「原理 → 官方实现 → 当前仓库 → 如何观察」阅读。第一次看时，可以先读第 1、2 和 5 节，再回来推公式。

## 1. 先认清三个问题

| 概念 | 要回答的问题 | 这份系统里的例子 |
| --- | --- | --- |
| 里程计 | 相对于启动建立的局部参考系，机器人怎么动了？ | Point-LIO 用 LiDAR 和 IMU 连续估计运动，供导航侧建立 `odom` 链 |
| 点云配准 | 给两份有重叠的点云，怎样旋转、平移其中一份，使同一物体重合？ | small_gicp 把近期扫描对齐到已有 PCD |
| 重定位 | 已经有地图时，如何获得或重新校准机器人相对地图的位姿？ | 当前节点以初值为起点做点云配准，并据此更新 `map → odom` |

一份点云就是一组三维坐标。两次扫描同一面墙，激光通常打在不同的位置，所以两份点云可能描述同一面墙，却没有逐点重合。配准需要同时解决两件事：哪些观测可能对应，以及怎么移动才能让这些观测更一致。

全文用 $T^{A}_{B}$ 表示 **把 B 系中的坐标换算到 A 系**。例如 $T^{map}_{odom}$ 把一个 `odom` 点换算成 `map` 点。ROS 的 TF 树上会把这条关系画成父帧 `map`、子帧 `odom`，即 `map → odom`。

## 2. 从 ICP 看点云怎么对齐

### 2.1 点到点 ICP

固定目标点云（target），移动源点云（source）。用 $p_i$ 表示源点，$q_i$ 表示本轮给它配到的目标点。一个刚体变换写成 $Tp_i=Rp_i+t$，$R$ 是旋转，$t$ 是平移。

1. 给一个初始 $T$，先按这个猜测把源点放到目标坐标系。
2. 对每个变换后的源点，在目标云里找最近的点。可以用 KdTree 加速，距离太远的配对可以丢弃。
3. 暂时固定这一轮的配对，求使平方距离之和最小的旋转和平移。标准点到点最小二乘可以用 SVD 先求旋转，再由两组匹配点的质心之差确定平移。
4. 用更新后的位姿重新找对应点。重复，直到更新很小或达到迭代上限。

$$
\min_{R,t}\sum_i \lVert q_i-(Rp_i+t)\rVert_2^2
$$

比如一份扫描里的墙在 $x=4$，地图里同一面墙在 $x=10$。先猜向右平移 $5.8$ m，扫描会落在 $x=9.8$，接下来可以再微调 $0.2$ m。这里用一维说明迭代，三维程序会同时考虑旋转和平移。如果初值把扫描放到另一面相似的墙旁，最近邻就可能一直选错。目标误差下降只能说明当前配对下对得更好。  
[Besl 与 McKay，A Method for Registration of 3-D Shapes](https://doi.org/10.1109/34.121791)

### 2.2 点到面 ICP

假设目标点 $q_i$ 附近是一面墙，$n_i$ 是垂直墙面的单位向量（法向量）。把误差投影到这个方向，得到点到平面的有符号距离。

$$
r_i=n_i^\top(Rp_i+t-q_i), \qquad
\min_{R,t}\sum_i r_i^2
$$

沿墙面滑动 20 cm，点可以依旧贴在墙上。垂直墙面偏 20 cm，残差就是 20 cm。这个区别使算法对墙面上采样位置不一致更宽容。也由此能看出，一面墙难以约束沿墙方向的移动，墙角、不同朝向的墙面和柱子能补充约束。这也解释了你之前读到的 Point-LIO「找近邻拟合平面，然后把点拉回墙面」。  
[Generalized-ICP 原论文，第 II 节回顾点到面方法](https://www.robots.ox.ac.uk/~avsegal/resources/papers/Generalized_ICP.pdf)

### 2.3 其他方法解决哪一步

| 方法 | 怎样比较两份点云 | 用在重定位的哪一步 |
| --- | --- | --- |
| GICP | 用源、目标两侧局部邻域的形状共同决定各方向的误差权重 | 有大致位置后做几何精配准 |
| NDT | 将目标点云按格子统计为高斯分布，移动源点，让其更符合目标格子的分布 | 也是一种扫描到地图配准方法，其收敛仍受初值和环境影响 |
| Scan Context | 把扫描围绕雷达划成环和扇区，用区块的高度结构建立场所描述，检索相似地点 | 从地图索引找粗候选，再交给 GICP 等方法求精确位姿 |

GICP 可以在一张大地图里找最近点，但最近邻以 **当前变换后的点的位置** 为中心。机器人从未知位置启动，或被搬到地图另一端时，通常先需要人工给初始位姿、使用场所检索，或通过其他信息提供粗候选。当前仓库这条 GICP 调用链使用一个初值做精配准，源码中没有从 Scan Context 检索多个候选并逐个验证的步骤。  
[NDT 原论文](https://doi.org/10.1109/IROS.2003.1249285) · [Scan Context 原论文](https://gisbi-kim.github.io/publications/gkim-2018-iros.pdf)

## 3. small_gicp 的论文、公式与官方实现

2009 年 Segal、Hähnel 和 Thrun 的 **Generalized-ICP** 解释配准模型。2024 年 Koide 的 **small_gicp** 软件论文解释如何用 C++ 模板和并行算法加速降采样、近邻搜索、局部几何估计和配准。官方库还提供其他 ICP 变体，本项目选用其中的 `GICPFactor` 与 OpenMP 归约。  
[GICP 原论文](https://www.robots.ox.ac.uk/~avsegal/resources/papers/Generalized_ICP.pdf) · [small_gicp 软件论文](https://doi.org/10.21105/joss.06948) · [small_gicp 官方仓库](https://github.com/koide3/small_gicp)

### 3.1 从近邻估计一小块表面的形状

对一个点收集 $k$ 个近邻 $x_j$。求均值 $\mu$，再统计邻域沿各个方向的散布。

$$
\mu=\frac{1}{k}\sum_j x_j,\qquad
S=\frac{1}{k}\sum_j(x_j-\mu)(x_j-\mu)^\top
$$

对 $S$ 做特征分解。一面墙上的点通常在墙面内散得较开，沿墙法线散得较窄。最小特征值对应的方向就可作为局部法向估计。官方实现保留特征向量矩阵 $U$，将特征值换成固定的 $(0.001,1,1)$ 来构造配准用的协方差：

$$
C=U\,\operatorname{diag}(0.001,1,1)\,U^\top
$$

可以想成给每个点加一个很薄的椭球。薄的方向是墙面法向，宽的两个方向沿着墙面。邻居不足 5 个时，所查官方源码将点的三维协方差设为单位矩阵。这些矩阵描述几何权重，ROS 位姿协方差需要另外估计。  
[官方邻域与协方差实现](https://github.com/koide3/small_gicp/blob/master/include/small_gicp/util/normal_estimation.hpp)

### 3.2 两份点云怎样一起决定误差

源点的局部协方差是 $C_{p_i}$，目标点的局部协方差是 $C_{q_i}$。先用 $R$ 把源点的椭球转到目标坐标系，再把两份协方差相加：

$$
r_i=q_i-(Rp_i+t),\qquad
\Sigma_i=C_{q_i}+R C_{p_i}R^\top,\qquad
E(T)=\frac12\sum_i r_i^\top \Sigma_i^{-1}r_i
$$

最后一项是马氏距离的平方乘以 $1/2$。协方差越小的方向，逆矩阵给予的惩罚越大。假设两侧都是方向一致的墙面，法向合计权重对应的方差为 $0.002$，沿墙为 $2$。同样偏 2 cm，法向在这个简化例子里的代价是沿墙的 1000 倍。这解释了为什么 GICP 能利用两侧局部几何，又依旧用最近点形成对应关系。  
[GICP 原论文，第 III 节](https://www.robots.ox.ac.uk/~avsegal/resources/papers/Generalized_ICP.pdf) · [官方 GICPFactor](https://github.com/koide3/small_gicp/blob/master/include/small_gicp/factors/gicp_factor.hpp)

### 3.3 代码每轮迭代做什么

1. **预处理**。先做体素降采样，让密集区域少保留一些点，再为源云与目标云估计每点协方差。目标 KdTree 供后续找最近目标点。这里有两种近邻搜索：计算协方差时找同一份云里的 $k$ 个邻居，配准时给每个源点找目标云里一个候选。
2. **生成点对**。`GICPFactor::linearize` 先算 $Tp_i$，用欧氏距离在目标 KdTree 找最近点。默认 `DistanceRejector` 按距离平方筛掉过远点对。通过后再算马氏误差。
3. **线性化**。把本轮配对与权重固定，在当前位姿附近用 $r_i(T\exp(\delta))\approx r_i+J_i\delta$ 估计小改动的影响。$\delta$ 包含三个旋转分量和三个平移分量。每个点贡献 $J_i^\top W_iJ_i$ 与 $J_i^\top W_ir_i$，其中 $W_i=\Sigma_i^{-1}$。并行归约把点的贡献加成 $6\times6$ 矩阵 $H$ 与六维向量 $b$。
4. **试走一步**。官方默认的 Levenberg–Marquardt（LM）解 $(H+\lambda I)\delta=-b$，用 $T_{\text{new}}=T\exp(\delta)$ 试走。如果代价降低或持平则接受，否则增加阻尼再试。这里的 $\exp$ 将六维小增量换成三维刚体变换。接受后若平移、旋转增量都足够小，就标记收敛；继续迭代时再按新位姿匹配。
5. **返回结果**。官方结果包括源到目标的 $T$、收敛标记、有效点对数、误差与线性化矩阵等。当前 ROS 节点只用收敛标记和 $T$ 决定接不接受本轮变换。

[体素降采样](https://github.com/koide3/small_gicp/blob/master/include/small_gicp/util/downsampling_omp.hpp) · [距离筛选](https://github.com/koide3/small_gicp/blob/master/include/small_gicp/registration/rejector.hpp) · [OpenMP 归约](https://github.com/koide3/small_gicp/blob/master/include/small_gicp/registration/reduction_omp.hpp) · [默认算法选项](https://github.com/koide3/small_gicp/blob/master/include/small_gicp/registration/registration.hpp) · [LM 优化](https://github.com/koide3/small_gicp/blob/master/include/small_gicp/registration/optimizer.hpp) · [收敛条件](https://github.com/koide3/small_gicp/blob/master/include/small_gicp/registration/termination_criteria.hpp)

## 4. 把公式对应到你的源码

`small_gicp` 是计算库，`small_gicp_relocalization` 是本仓库把计算接入 ROS 2 的节点。构建通过 `find_package(small_gicp REQUIRED)` 查找已安装的库，没有在这里锁定它的源码提交。上一节的实现细节来自官方 `master`，下面的回调、参数和数据流来自本仓库。  
[本地 CMakeLists.txt，21 行](../src/rm_sentry_nav/small_gicp_relocalization/CMakeLists.txt#L21)

| 阶段 | 本仓库做了什么 | 对应的计算或接口 |
| --- | --- | --- |
| 加载地图 | `loadGlobalMap()` 读取 launch 指定的 PCD，再通过 `lookupTransform(base_frame, lidar_frame, ...)` 把加载的整份地图按代码约定转换一次 | 构造配准目标。后续求解把转换后的目标坐标作为 `map` 使用。原 PCD 的制作坐标约定需要和这里匹配 |
| 准备目标 | 构造函数对地图做体素降采样、计算协方差、建立目标 KdTree | 得到 $q_i$、$C_{q_i}$ 和可复用的目标搜索索引 |
| 收集源点 | `registeredPcdCallback()` 订阅 `registered_scan`，记下消息时间与 frame ID，直接拼接 XYZ | 得到近期多帧的 $p_i$。上游已经统一到 `odom`，所以机器人移动时点仍可拼在同一组轴上。此回调没有按 frame ID 重投影 |
| 求解 | `performRegistration()` 对累积云降采样、估计协方差，再调用 `align(*target_, *source_, *target_tree_, previous_result_t_)` | 上轮变换是 $T_0$，库返回 $T_{\mathrm{target}\leftarrow\mathrm{source}}$。源码另建了 `source_tree_`，这次 `align` 的近邻索引参数只传目标树 |
| 接受结果 | 若 `result.converged` 为真，更新当前结果与下轮初值；否则保留现有结果并打日志。一次正常配准尝试结束后清空累积点云 | 每轮使用新近点云，沿用上一轮校正作为初值。节点未按有效点数、误差或位姿跳变量做额外验收 |
| 发布 | `publishTransform()` 把当前结果作为父帧 `map`、子帧 `odom` 的 TF 广播；平移和四元数来自配准变换 | 输出 $T^{map}_{odom}$，节点没有单独发布全局 `Odometry` 消息或定位状态话题 |

[构造与地图预处理，59 行](../src/rm_sentry_nav/small_gicp_relocalization/src/small_gicp_relocalization.cpp#L59) · [加载地图，109 行](../src/rm_sentry_nav/small_gicp_relocalization/src/small_gicp_relocalization.cpp#L109) · [点云回调与配准，137 行](../src/rm_sentry_nav/small_gicp_relocalization/src/small_gicp_relocalization.cpp#L137) · [TF 发布，195 行](../src/rm_sentry_nav/small_gicp_relocalization/src/small_gicp_relocalization.cpp#L195)

### 4.1 初值与运行频率

- **第一次配准**使用 YAML 的 `init_pose: [x, y, z, roll, pitch, yaw]`，平移用米、角度用弧度。源码将它直接写入 $T^{map}_{odom}$，旋转按 $R_z R_y R_x$ 组装。两套配置默认为单位变换。
- **后续配准**通常从上次接受的变换出发。收到 RViz 的 `initialpose` 时，程序把消息位姿当作 $T^{map}_{robot\_base}$，用最新 TF 取 $T^{robot\_base}_{scan}$。正常情况下 scan 的 frame 是 `odom`，相乘便得到新的 $T^{map}_{odom}$。回调同时替换当前发布值与下次初值。它不消费消息中的协方差，也没有按消息时间或 `header.frame_id` 重新变换初始位姿。等扫描已到、TF 已联通后，将 RViz 固定帧设为 `map` 再给初值。
- **频率**由两个墙钟定时器决定，约每 500 ms 尝试配准（名义 2 Hz），每 50 ms 尝试广播当前 TF（名义 20 Hz）。新的点云到达时会更新 `last_scan_time_`，广播的时间戳用最近扫描时间加 0.1 s。20 Hz 可以重复发送同一校正，停帧时还可能重复同一时间戳。首次成功之前也可能广播默认初值，地图空时会跳过配准。要结合地图载入日志、点云和 TF 变化判断是否已经对齐。

[初值回调，221 行](../src/rm_sentry_nav/small_gicp_relocalization/src/small_gicp_relocalization.cpp#L221) · [定时器，100 行](../src/rm_sentry_nav/small_gicp_relocalization/src/small_gicp_relocalization.cpp#L100)

### 4.2 有效参数怎么理解

下面是默认实机和仿真导航使用的 YAML 值。独立启动节点时，代码声明的默认值可能不同。

| 配置项 | 当前值 | 读法与调整影响 |
| --- | --- | --- |
| `global_leaf_size` | 0.10 m | 目标 PCD 的体素边长。增大可减少目标点和搜索量，过大会抹去细窄结构 |
| `registered_leaf_size` | 0.05 m | 在线源云的体素边长。增大通常减轻每轮计算量，过大会减少可匹配细节 |
| `num_neighbors` | 20 | 每个点估计协方差时的邻域大小。越大越平滑，也越可能跨过墙角，把两个面混在一起 |
| `max_dist_sq` | 10.0 m² | 点对距离平方门限，等于约 3.16 m。放宽可留下较远候选，也会接纳更多错误配对。它约束单个对应点，不能解读为允许机器人位姿偏差 3.16 m |
| `num_threads` | 4 | 传入协方差估计、KdTree 构建及配准归约。这里的降采样调用未显式传线程数。线程数应与 Point-LIO、Gazebo 等进程一起看 |
| `input_cloud_topic` | `registered_scan` | 源云入口。默认数据已经在 `odom` 中；随意改成雷达原始点云会改变变换的语义 |
| `map_frame`、`odom_frame` | `map`、`odom` | 广播 TF 的父子帧，应与上下游一致 |
| `base_frame`、`lidar_frame` | `base_footprint`、`front_mid360` | 地图加载阶段查询的坐标系，启动卡在 TF 重试时可以沿这条关系检查 |
| `robot_base_frame` | 实机 `base_link`，仿真 `gimbal_yaw` | 节点对 RViz 初值所采用的机器人参考帧 |
| `init_pose`、`prior_pcd_file` | 六个零；PCD 由 launch 提供 | 分别决定启动初值和场地地图。更换场地时先核验地图和初值，再考虑距离门限 |

最大外层迭代次数 `10`、两个定时器周期和时间戳偏移都写在 C++ 中。两套 YAML 还留有 `use_ndt`、`error_threshold`、`skip_step`、`debug`、`ndt_resolution` 和 `ndt_num_threads`，当前节点没有声明并读取这些参数。即使写着 `use_ndt: true`，调用链也走 `Registration<GICPFactor, ParallelReductionOMP>`。

[实机 YAML，166 行](../src/rm_sentry_nav/pb2025_nav_bringup/config/reality/nav2_params.yaml#L166) · [仿真 YAML，163 行](../src/rm_sentry_nav/pb2025_nav_bringup/config/simulation/nav2_params.yaml#L163) · [C++ 参数声明，31 行](../src/rm_sentry_nav/small_gicp_relocalization/src/small_gicp_relocalization.cpp#L31)

## 5. Point-LIO 和 small_gicp 怎样协同

### 5.1 两种配准用的是两张不同来源的地图

Point-LIO 用 IMU 与逐点 LiDAR 观测估计运动。它在自己在线维护的 iVox 点云里找近邻、拟合平面，用点到面的残差更新状态。它输出 `cloud_registered` 和 `aft_mapped_to_init`，分别表示配准点云和里程计。实机和仿真 YAML 都将 Point-LIO 的 `prior_pcd.enable` 设成 `False`。与此同一条启动链上的重定位节点会单独加载先验 PCD，用近期扫描来提供场地约束。两个模块里的地图、状态和误差各自独立。  
[Point-LIO 论文](https://doi.org/10.1002/aisy.202200459) · [iVox 近邻与平面拟合，131 行](../src/rm_sentry_nav/point_lio/src/Estimator.cpp#L131) · [Point-LIO 两个话题，383 行](../src/rm_sentry_nav/point_lio/src/laserMapping.cpp#L383) · [Point-LIO 公式学习指南](POINT_LIO_PAPER_AND_IMPLEMENTATION.md)

~~~mermaid
flowchart TD
    A["LiDAR + IMU<br/>实机驱动或 Gazebo 话题"] --> B["Point-LIO<br/>连续估计局部运动"]
    B -->|"cloud_registered 和 aft_mapped_to_init"| C["loam_interface<br/>换算为 odom 表达"]
    C -->|"registered_scan"| D["small_gicp_relocalization<br/>近期点云对齐先验地图"]
    P["先验三维 PCD"] --> D
    C -->|"registered_scan 和 lidar_odometry"| E["sensor_scan_generation<br/>同步点云与里程计"]
    E -->|"发布 odom → base_footprint"| F["TF2 查询机器人在 map 中的位姿"]
    D -->|"发布 map → odom"| F
    F --> G["Nav2"]
    Q["二维占据地图<br/>map_server"] --> G
~~~

图按默认定位模式的源码绘制。已核对话题与 TF 所在分支；实时话题频率、对应时刻的 TF 可用性、实际 PCD 对齐质量需在仿真或实机运行时验证。`sensor_scan_generation` 还发布 `odometry`，并把扫描转换回雷达坐标系发布为 `sensor_scan`，供后续感知使用。  
[loam_interface 的变换和发布，48 行](../src/rm_sentry_nav/loam_interface/src/loam_interface.cpp#L48) · [sensor_scan_generation 的同步和 TF，53 行](../src/rm_sentry_nav/sensor_scan_generation/src/sensor_scan_generation.cpp#L53)

### 5.2 两段 TF 拼起来才是机器人在地图中的位姿

~~~mermaid
flowchart LR
    M["map<br/>场地地图"] -->|"small_gicp 校正"| O["odom<br/>连续的局部参考系"]
    O -->|"Point-LIO 经导航接口提供"| B["base_footprint<br/>底盘参考系"]
~~~

$$
T^{map}_{base\_footprint}
= T^{map}_{odom}\,T^{odom}_{base\_footprint}
$$

从机器人上的一点出发，先用右边那一项转到 `odom`，再用左边那一项转到 `map`。例如，配准发现墙要在 `odom` 的基础上整体平移 $+6$ m 才与地图墙重合。若底盘在 `odom` 的 $x=2$ m，那么在这条一维算例里，底盘在 `map` 的 $x=8$ m。实际三维变换还有旋转，需按顺序相乘。

这样分工的好处是：两次校正之间，新的局部位姿仍能沿 `odom` 连续更新；一旦 GICP 纠正了地图偏移，地图位姿也跟着修正。比如机器人在 `odom` 中仍平滑向前，`map → odom` 的一次跳变却可能让 RViz 里地图坐标下的机器人突然挪一点。校正通过 TF 应用在下游，源码链路没有将其反馈到 Point-LIO 的滤波器或 iVox 地图里。  
[ROS REP-105 对 map 与 odom 的定义](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst)

本项目的局部 costmap 以 `odom` 为参考，全局 costmap 用 `map`。Nav2 实际查询的机器人帧是实机的 `base_link_fake` 或仿真的 `gimbal_yaw_fake`，还要经过真实运行时的后续机器人 TF。若局部避障看起来正常，但全局墙体与扫描整体错开，优先观察 `map → odom` 和地图原点。若连 `odom` 下的扫描都拖影或静止时持续移动，则先排查 Point-LIO、时间同步和雷达外参。  
[实机 costmap，480 行](../src/rm_sentry_nav/pb2025_nav_bringup/config/reality/nav2_params.yaml#L480) · [仿真 costmap，528 行](../src/rm_sentry_nav/pb2025_nav_bringup/config/simulation/nav2_params.yaml#L528)

### 5.3 哪些情况位置仍会不准

| 现象 | 先理解什么 | 首先核对 |
| --- | --- | --- |
| 一启动就整体偏移或转了角度 | GICP 从初值附近找配对，地图自身也有坐标约定 | 检查 2D 地图与经过加载变换后的 PCD 是否同向、同原点，再检查初值和 TF |
| 走廊横向贴墙，但沿走廊漂移 | 平行墙给横向提供约束，沿墙几何变化很少 | 观察到有墙角或柱子的位置时，校正是否更稳定 |
| 地图里跳到了另一段相似结构 | 重复环境可能让错误点对也取得较低误差 | 叠加点云，找能区分两处的特征；回看初始位置 |
| TF 有消息但定位不稳定 | 收敛是数值停止条件。旧估计与默认初值也可能被广播 | 查看配准日志、扫描重叠、TF 时间戳，核对连续多帧墙角与柱子的位置 |
| 运动快时才错开 | 时间偏差或畸变会让累积的点云变厚，地图也更难对齐 | 对比静止与运动时 `odom` 中的点云，检查 LiDAR、IMU 时间和外参 |

## 6. 实机与仿真怎样边看边学

| | 实机 | 仿真 |
| --- | --- | --- |
| 入口 | 现有入口 `build_nav.sh` 传入 `slam:=False`、`use_composition:=False` | `run_sim.sh` 启动 Gazebo，`sim_nav.sh` 默认走定位模式；仿真 launch 默认使用组件容器 |
| PCD 默认目录 | `pcd/reality/<world>.pcd` | `pcd/simulation/<world>.pcd` |
| 二维地图默认目录 | `map/reality/<world>.yaml` 及其中引用的图像 | `map/simulation/<world>.yaml` 及其中引用的图像 |
| 默认 ROS 命名空间 | 空 | `red_standard_robot1` |

launch 从 bringup 包的 share 目录组装地图路径。PCD 用于三维配准，二维 YAML 与图像用于全局规划，同名只说明选了同一个 `world`，实际地图原点和几何需要核对。学习本链路时沿用默认定位模式。若手动切 `slam`，还应看是否启用了 composition：独立节点分支用 `not slam` 控制 GICP，组件分支定义的 GICP 组件没有同样的条件。  
[实机入口](../build_nav.sh) · [仿真入口](../sim_nav.sh) · [实机地图配置，82 行](../src/rm_sentry_nav/pb2025_nav_bringup/launch/rm_sentry_reality_launch.py#L82) · [仿真地图配置，91 行](../src/rm_sentry_nav/pb2025_nav_bringup/launch/rm_sentry_simulation_launch.py#L91) · [定位节点启动，166 行](../src/rm_sentry_nav/pb2025_nav_bringup/launch/localization_launch.py#L166) · [组件分支，227 行](../src/rm_sentry_nav/pb2025_nav_bringup/launch/localization_launch.py#L227)

### 建议观察顺序

1. **先看 `odom`**。默认定位模式启动后，在 RViz 中将 Fixed Frame 设为 `odom`，显示 `registered_scan` 和 TF。看机器人局部位姿是否连续。同一面静止的墙在 `odom` 里通常应大体停在原位置。
2. **再看 `map`**。把 Fixed Frame 改为 `map`，叠加同一份点云和二维地图，用墙角、柱子交叉核对。若地图带有不能被雷达扫描到的虚拟障碍，以实际可见结构为参照。
3. **同时观察两段 TF**。小幅改变地图初值前后，对照 `map → odom` 和 `odom → base_footprint`。前者可以调整，后者应保持局部连续。优先在仿真练习，实机做此观察时保持机器人静止，避免正在执行的导航目标受位姿跳变影响。
4. **最后理解参数**。保持地图、初值和观测位置相同，每次只改一个量。CPU 忙时先看点云体素边长和实际配准耗时；对错墙时先查初值和地图，再考虑点对距离门限。

实机默认话题下，可用下面的命令观察。仿真先用列表确定命名空间，将扫描话题换成实际路径，例如 `/red_standard_robot1/registered_scan`。如果 TF 走带命名空间的话题，将 `tf2_echo` 的 `/tf` 和 `/tf_static` 重映射到列表查到的实际话题。仿真也可按需要将检查节点设为 `use_sim_time:=true`。

~~~bash
ros2 topic list -t
ros2 topic echo /registered_scan --field header --once
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo map base_footprint
~~~

读完后可以用三个问题自测：

1. 如果 `registered_scan` 已经在 `odom` 中，为什么 GICP 的结果可以直接发布为 `map → odom`？因为目标地图用 `map` 表达，配准求的正是把源云 `odom` 换算到目标 `map` 的变换。
2. 如果看到 TF 广播约 20 Hz，是否说明每秒进行了 20 次配准？配准定时器的名义频率为 2 Hz，广播定时器可以重复发送当前估计。
3. 为什么单面墙已经对齐，位置仍可能错？沿墙方向的约束很弱。你还需要其他方向的表面、可辨识的几何结构和合理的初值来判定地图位置。
