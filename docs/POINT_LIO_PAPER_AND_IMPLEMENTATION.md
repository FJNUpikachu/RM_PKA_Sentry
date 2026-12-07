# Point-LIO 论文精读与 ROS 2 源码对照

第一部分从原论文和 HKU-MaRS 官方代码出发，建立算法直觉。第二部分沿本仓库默认定位入口追踪公式。已有的 [Point-LIO 学习指南](POINT_LIO_STUDY_GUIDE.md) 可以用来查启动方式和话题。

## 第一部分｜论文与官方实现

### 1. Point-LIO 在解决什么问题

想象机器人转着弯扫过一面墙。一帧点云里的点往往是先后测到的。若两点相隔 40 ms，转速是 2 rad/s，两个采样时刻的姿态就相差约 4.6°。对 5 m 远的点来说，误用姿态可能带来约 40 cm 的投影偏差。Point-LIO 根据**各点的采样时刻**推进位姿，用对应时刻的姿态把点投到地图。即使驱动整包发点，软件也能按包内时间处理。

IMU 能很快感知运动，偏置却会随积分产生漂移。雷达用墙面、地面等几何信息约束位姿。两者以各自的测量残差更新同一份状态，这就是本文的**紧耦合**。输出的是相对启动参考系的里程计估计，以及用来继续匹配的点云地图。[论文第 4.4 和 5.1 节](https://chennan.site/files/AIS-Point.pdf#page=7)

```mermaid
flowchart TD
    A["取下一条雷达点或 IMU 样本"] --> B["按采样时间预测状态和协方差"]
    B --> C{"观测类型"}
    C -->|"雷达"| D["投影、找近邻、拟合局部平面"]
    C -->|"IMU"| E["逐轴检查饱和、计算观测残差"]
    D -->|"有有效匹配"| F["EKF 校正状态和协方差"]
    E -->|"有可用轴"| F
    D -->|"无有效匹配"| G["保留预测"]
    E -->|"无可用轴"| G
    F --> H["把状态交给下一事件"]
    G --> H
    F -->|"雷达事件"| I["按校正的位姿更新地图"]
    G -->|"雷达事件，按论文算法"| J["按预测的位姿入图"]
```

### 2. 状态与预测 · 式 (2)–(4)、(9)–(11)

用 $G$ 表示世界系，$I$ 表示 IMU 系，$L$ 表示雷达系。$R$ 将向量从 $I$ 转到 $G$。$p,v,g$ 分别是世界系的位置、速度、重力向量，$\omega,a$ 是 IMU 系的角速度和比力，$b_g,b_a$ 是两种传感器偏置。论文把初始 IMU 帧作为世界参考。

$$
x=(R,p,v,b_g,b_a,g,\omega,a),\qquad x\in SO(3)\times\mathbb R^{21}.
$$

旋转用三个小角度表示误差，其余七组各有三个分量，所以误差状态共 **24 维**。$\boxplus$ 表示把误差加回状态。位置直接相加，姿态用 $R\operatorname{Exp}([\delta\theta]_\times)$ 合成，其中 $[u]_\times v=u\times v$。

| 方程 | 怎么读 |
| --- | --- |
| $\dot R=R[\omega]_\times$ | 按估计的角速度转动 |
| $\dot p=v$ | 按速度移动 |
| $\dot v=Ra+g$ | 把比力转到世界系，再加上重力 |
| $\dot g=0,\ \dot b_g=n_{b_g},\ \dot b_a=n_{b_a}$ | 重力固定，偏置受过程噪声驱动 |
| $\dot\omega=w_g,\ \dot a=w_a$ | 角速度与比力在短时间内沿用先前估计，过程噪声允许它们变化 |

静止且坐标轴对齐时，若世界 $z$ 轴向上，则 $a_z\approx+9.81$、$g_z\approx-9.81$，二者相加得到接近零的世界加速度。$\omega,a$ 属于滤波器的状态，IMU 的原始读数在后面的观测更新使用。取过程噪声均值为零，步长 $\Delta t$ 为相邻测量事件采样时间差，式 (9) 的一阶预测可展开为

$$
R^-=R\operatorname{Exp}([\omega\Delta t]_\times),\qquad
p^-=p+v\Delta t,\qquad
v^-=v+(Ra+g)\Delta t.
$$

还要传播误差协方差 $P$。对角线表示各误差的方差，非对角线表示误差之间的关联。

$$
P^-=F_xPF_x^\top+F_wQF_w^\top .
$$

$F_x$ 描述已有误差如何传播，$F_w$ 描述过程噪声如何进入状态，$Q$ 是其协方差。例如姿态有偏差，$Ra$ 的方向就会偏，速度也跟着偏。在后面的更新中，姿态和速度的交叉协方差也让雷达有机会间接修正速度。 [论文运动模型](https://chennan.site/files/AIS-Point.pdf#page=4) · [论文传播公式](https://chennan.site/files/AIS-Point.pdf#page=5)

### 3. 雷达观测 · 式 (5)、(6)、(12)、(13)

拿到一个雷达点 $p_L$，先用外参 $(R_{IL},t_{IL})$ 变换到 IMU 系，再用该点采样时刻的预测位姿转到地图。

$$
u=R_{IL}p_L+t_{IL},\qquad \hat p_G=R^-u+p^- .
$$

在 $\hat p_G$ 附近取地图近邻，拟合局部平面。设 $n$ 为单位法向，$q$ 为平面上一点，$d=-n^\top q$。理想情况下点落在平面上，因此期望观测值是零。

$$
h_L(x^-)=n^\top(\hat p_G-q)=n^\top\hat p_G+d,\qquad r_L=0-h_L(x^-).
$$

$h_L$ 是有符号的点到平面距离，$r_L$ 是给卡尔曼更新的创新量。单点只提供一个标量，因此一面平墙主要约束法向上的误差，沿墙移动的量还要由其他几何、IMU 和历史状态约束。论文还用噪声雅可比 $D_L$ 把三维点的测量噪声投影到平面法向。

位置或姿态稍微改变，距离会改变多少？对 $h_L$ 做一阶展开，就得到位置列 $n^\top$ 和姿态列 $-n^\top R^-[u]_\times$。

$$
h_L(x^-\boxplus\delta x)\approx h_L(x^-)
+n^\top\delta p-n^\top R^-[u]_\times\delta\theta .
$$

这就是观测雅可比 $H_L$ 的关键部分，其他状态列为零。论文写的是姿态列在前，位置列在后。[论文雷达观测](https://chennan.site/files/AIS-Point.pdf#page=5) · [论文残差与雅可比](https://chennan.site/files/AIS-Point.pdf#page=6)

### 4. IMU 观测与饱和 · 式 (7)、(14)、(15)

陀螺仪和加速度计测得的是实际运动、偏置与噪声的叠加。用实际读数减去预测读数，得到六维创新量。

$$
y_I=\begin{bmatrix}\omega_m\\a_m\end{bmatrix},\qquad
h_I(x)=\begin{bmatrix}\omega+b_g\\a+b_a\end{bmatrix},\qquad
r_I=y_I-h_I(x^-).
$$

例如，陀螺仪 $z$ 轴的预测读数是角速度加偏置。这一次读数只能约束两者之和，历史状态与雷达提供的姿态约束帮助滤波器区分它们。式 (15) 中，角速度与偏置这两组列都含单位块，原因就是两者系数均为 1。

达到量程的轴可能已经被截断。论文逐轴检查，每个饱和轴退出这次更新，其余轴仍然可用。运动模型继续预测，后续有效的激光几何与 IMU 读数仍能校正。如果长时间饱和，同时缺少有效几何约束，估计仍可能漂移。[论文 IMU 模型](https://chennan.site/files/AIS-Point.pdf#page=5) · [论文逐轴处理](https://chennan.site/files/AIS-Point.pdf#page=6)

### 5. 从残差得到位姿修正 · 式 (16)–(24)

把两种观测统一写成 $r\approx H\delta x+Dn$。$H$ 描述哪些状态能解释残差，$D$ 将传感器噪声映射到残差空间。若传感器噪声协方差是 $\mathcal R$，则残差噪声协方差为 $R_z=D\mathcal R D^\top$。式 (19) 同时惩罚**观测解释不了的误差**和**相对预测状态的改动**，两项各按其协方差加权。

$$
S=HP^-H^\top+R_z,\quad K=P^-H^\top S^{-1},\quad
\delta x=Kr,\quad x^+=x^-\boxplus\delta x.
$$

$K$ 是增益，它把观测残差换成各状态分量的修正。式 (20) 先计算旧误差坐标下的 $P_{\mathrm{corr}}=(I-KH)P^-$。式 (23)–(24) 再用 $J P_{\mathrm{corr}}J^\top$ 将协方差映射到修正后状态的误差坐标，主要涉及姿态部分。

**手算例子。** 只估计沿 $x$ 轴的位移。墙在 $x=5.00$ m，点按预测位姿投到 $x=5.20$ m，墙法向沿 $+x$。此时距离为 $+0.20$ m，创新量为 $-0.20$ m。取 $H=1$、$P^-=0.04\ \mathrm{m^2}$、$R_z=0.01\ \mathrm{m^2}$，则 $K=0.8$，修正量为 $-0.16$ m。重新投影同一个雷达点得到 $x=5.04$ m。完整系统会通过雅可比和交叉协方差同时修正多个分量。[论文滤波更新](https://chennan.site/files/AIS-Point.pdf#page=6)

### 6. 用官方代码理解 Algorithm 1

1. 取下一条观测，把状态和协方差预测到采样时刻。
2. 遇到雷达点，就找平面、计算点面残差，匹配成功后校正，并用更新后的位姿入图。论文算法中，缺少平面匹配时会保留预测并允许按预测位姿入图。
3. 遇到 IMU，就选择未饱和的通道，更新同一份状态。把此次结果交给下一条观测。
4. 官方 `point-lio-with-grid-map` 分支还负责点云接收、初始化和降采样。`laserMapping.cpp` 按时间排序，并把时间值相同的点放在一组。`Estimator.cpp` 实现运动模型与两种观测，`esekfom.hpp` 实现传播和更新。论文实验使用 ikd-Tree，官方这个分支使用 iVox 做邻域检索，仍然使用同样的点到面观测思路。

[论文 Algorithm 1](https://chennan.site/files/AIS-Point.pdf#page=7) · [官方主循环](https://github.com/hku-mars/Point-LIO/blob/point-lio-with-grid-map/src/laserMapping.cpp) · [官方估计模型](https://github.com/hku-mars/Point-LIO/blob/point-lio-with-grid-map/src/Estimator.cpp)

## 第二部分｜在 RM_PKA_Sentry_2027 中追代码

### 7. 实机和仿真从哪里进入

默认定位入口用 `pb2025_nav_bringup` 的 `localization_launch.py` 启动 `point_lio` 包的 `pointlio_mapping`。实机和仿真给这个节点传不同的 YAML，两者均设为 `use_imu_as_input: false` 和 `mapping.imu_en: true`，所以读这里的主路径时跟 **`kf_output`**。`output` 指 IMU 读数作为观测模型的输出，对应论文式 (7)。

```mermaid
flowchart LR
    L["实机 MID-360<br/>livox/lidar"] --> P["Point-LIO<br/>预处理与时间同步"]
    S["Gazebo 点云"] --> C["点云转换器<br/>velodyne_points"]
    C --> P
    I["实机或仿真 IMU<br/>livox/imu"] --> P
    P --> E["kf_output<br/>预测、IMU 更新、雷达更新"]
    E <-->|"查近邻 / 点云入图"| M["iVox 局部地图"]
    E --> O["aft_mapped_to_init<br/>cloud_registered"]
    O --> A["loam_interface"]
    A --> B["sensor_scan_generation"]
    B --> N["导航侧里程计、扫描点云和底盘 TF"]
    A --> G["small_gicp_relocalization<br/>对齐先验 PCD"]
    G --> T["map → odom"]
```

图按源码和默认配置绘制。待运行核对的关系包括实际话题命名空间、点内时间跨度、实际发布频率及 TF 发布者。[定位启动入口](../src/rm_sentry_nav/pb2025_nav_bringup/launch/localization_launch.py#L123) · [导航侧启动入口](../src/rm_sentry_nav/pb2025_nav_bringup/launch/navigation_launch.py#L143)

### 8. 采样时间如何进入滤波器

1. **解包。** 实机 `livox/lidar` 使用 Livox `CustomMsg`，每个点的 `offset_time` 以纳秒换算到毫秒。仿真用 `velodyne_points` 的 `PointCloud2`，预处理用 `timestamp_unit` 解释点内 `time`。两条路径都利用点类型的 `curvature` 保存毫秒偏移。
2. **同步。** `sync_packages()` 用起始时间加最大点内偏移得到扫描结束时间，并等待 IMU 缓存覆盖到该时刻。
3. **排序。** 主循环按 `curvature` 排序，`time_compressing()` 将时间值相同的点放到同一组。组时刻为 `pcl_beg_time + curvature / 1000.0`。进入这一组前处理较早的 IMU，再预测到组时刻并做雷达更新。
4. **分开推进。** 当前 `prop_at_freq_of_imu: true`，主循环在 IMU 处理段推进协方差，仍会把名义状态预测到雷达组时刻。读 `predict()` 的最后两个布尔值时，分别看 `predict_state` 和 `prop_cov`。

[Livox 解包](../src/rm_sentry_nav/point_lio/src/preprocess.cpp#L349) · [Velodyne 解包](../src/rm_sentry_nav/point_lio/src/preprocess.cpp#L414) · [同步](../src/rm_sentry_nav/point_lio/src/li_initialization.cpp#L182) · [时间分组](../src/rm_sentry_nav/point_lio/include/common_lib.h#L116) · [主循环](../src/rm_sentry_nav/point_lio/src/laserMapping.cpp#L573)

**仿真中先核对点内时间。** 点云转换器填写 `(point_id % horizon_scan_) * 0.1f / horizon_scan_`，数值尺度像秒，YAML 的 `timestamp_unit: 2` 则表示微秒。若实际进入读取 `time` 的分支，且最大值约 `0.1`，秒和微秒的解释相差 $10^6$ 倍。预处理还有用方位角推算时间的分支，仍需用实际消息确认命中的分支与扫描跨度。[仿真转换器](../src/rm_sentry_nav//ign_sim_pointcloud_tool/src/point_cloud_converter.cpp#L75) · [仿真配置](../src/rm_sentry_nav/pb2025_nav_bringup/config/simulation/nav2_params.yaml#L36) · [单位换算](../src/rm_sentry_nav/point_lio/src/preprocess.cpp#L53)

### 9. 状态与传播对应哪些变量

论文误差状态是 24 维。本地 `state_output` 另存 LiDAR 到 IMU 的外参旋转和平移，合计 30 维。源码从零开始的分量下标如下。

| 下标 | 字段 | 物理含义 |
| --- | --- | --- |
| 0–5 | `pos`、`rot` | 世界位置、IMU 姿态 |
| 6–11 | `offset_R_L_I`、`offset_T_L_I` | LiDAR 到 IMU 的外参 |
| 12–20 | `vel`、`omg`、`acc` | 世界速度、IMU 系角速度与比力 |
| 21–29 | `gravity`、`bg`、`ba` | 世界重力、两种 IMU 偏置 |

`get_f_output()` 把 `vel`、`omg`、`rot * acc + gravity` 写入位置、姿态与速度导数。`df_dx_output()` 填传播雅可比。例如速度对比力的块是 $R$，因为比力旋转到世界系才进入速度变化。`predict()` 用 `x_.oplus(f_, dt)` 推进名义状态，协方差传播显式加上 `Q * (dt * dt)`。这是源码使用的过程噪声离散形式。`process_noise_cov_output()` 还填了速度噪声块，读参数时要以本地矩阵的块为准。[状态声明](../src/rm_sentry_nav/point_lio/include/common_lib.h#L28) · [过程噪声](../src/rm_sentry_nav/point_lio/src/Estimator.cpp#L42) · [运动模型](../src/rm_sentry_nav/point_lio/src/Estimator.cpp#L68) · [雅可比](../src/rm_sentry_nav/point_lio/src/Estimator.cpp#L98) · [传播代码](../src/rm_sentry_nav/point_lio/include/IKFoM/IKFoM_toolkit/esekfom/esekfom.hpp#L144)

### 10. 雷达观测怎么写成代码中的 z 和 h_x

1. **转坐标。** `pointBodyToWorld()` 依次执行 LiDAR 到 IMU、IMU 到世界。两套 YAML 都关掉 `extrinsic_est_en`，此时用固定的 `Lidar_R_wrt_IMU`、`Lidar_T_wrt_IMU`。
2. **找邻居并拟合。** `h_model_output()` 从 iVox 找预测点附近的地图点，调用 `esti_plane()` 拟合并归一化平面。`plane_thr` 检查近邻到平面的距离。然后用 `p_norm > match_s * pd2 * pd2` 筛选当前点，其中 `p_norm` 是点在雷达坐标系的距离，`pd2` 是有符号的平面距离。在点距离相同的前提下，增大 `match_s` 会让筛选更严格。
3. **写创新量。** `ekfom_data.z(m)` 等于 $-(n^\top\hat p_G+d)$，就是式 (12)。计算时 `normvec->points[j].intensity` 暂存的是平面常数 $d$。
4. **写雅可比。** `h_x` 每行 12 列，依次对应位置、姿态、外参旋转、外参平移。`C` 为 $R^\top n$，`A` 为 $[u]_\times C$，转置后对应姿态列 $-n^\top R[u]_\times$。固定外参时后六列为零。同一时间组内多个有效点对应多行。没有有效匹配时整组跳过雷达校正。
5. **更新状态和地图。** 更新函数用 `z`、`h_x` 和协方差算增益，通过 `x_.boxplus(dx_)` 应用修正。成功后主循环重新投影该组点，之后由增量入图逻辑存入 iVox。启动时先用一批点建立地图，后续匹配才有近邻可找。

[投影](../src/rm_sentry_nav/point_lio/src/Estimator.cpp#L364) · [近邻与门限](../src/rm_sentry_nav/point_lio/src/Estimator.cpp#L218) · [平面拟合](../src/rm_sentry_nav/point_lio/include/common_lib.h#L177) · [创新量与雅可比](../src/rm_sentry_nav/point_lio/src/Estimator.cpp#L286) · [雷达更新与重投影](../src/rm_sentry_nav/point_lio/src/laserMapping.cpp#L677)

### 11. IMU 观测和滤波更新如何实现

`h_model_IMU_output()` 构造残差的代码是 `angvel_avr - s.omg - s.bg` 和 `acc_avr * G_m_s2 / acc_norm - s.acc - s.ba`。第二个表达式先把原始加速度读数换到与状态一致的尺度，`G_m_s2` 取配置重力向量的模长。饱和判断直接用原始读数，每个轴达到阈值绝对值的 99% 时，置位 `satu_check` 并将其残差设为零。

`update_iterated_dyn_share_IMU()` 用 `P_.col(15 + l) + P_.col(24 + l)` 构造未饱和轴的 $PH^\top$。前三轴对应 `omg + bg`，后三轴对应 `acc + ba`，正好是式 (15) 两个单位块在本地状态顺序下的实现。饱和通道同时从交叉协方差计算中屏蔽。

**函数名带 `iterated`，实际初始化只让更新循环执行一轮。** 雷达有效残差行数少于状态维数时，代码将 `lidar_meas_cov` 作为标量加到创新协方差的对角线，对应式 (20) 的量测空间求法。行数达到状态维数时，源码另一个分支将同一个 `m_noise` 用作乘数。两支对该值的用法不同，分析实测时应结合实际行数。滤波更新直接写回简化协方差式，该处没有论文式 (24) 显式的 $JPJ^\top$ 重投影。

[IMU 残差及饱和](../src/rm_sentry_nav/point_lio/src/Estimator.cpp#L324) · [单轮更新初始化](../src/rm_sentry_nav/point_lio/include/IKFoM/IKFoM_toolkit/esekfom/esekfom.hpp#L125) · [雷达更新](../src/rm_sentry_nav/point_lio/include/IKFoM/IKFoM_toolkit/esekfom/esekfom.hpp#L196) · [IMU 更新](../src/rm_sentry_nav/point_lio/include/IKFoM/IKFoM_toolkit/esekfom/esekfom.hpp#L251)

### 12. 实机与仿真应读哪些参数

| 参数 | 实机 | 仿真 | 和公式的关系 |
| --- | --- | --- | --- |
| `common.lid_topic` / `preprocess.lidar_type` | `livox/lidar` / `1` | `velodyne_points` / `2` | 决定输入和解析分支 |
| `preprocess.timestamp_unit` | `3` | `2` | 点内时间单位枚举。实机当前 CustomMsg 分支按 `offset_time` 换算 |
| `mapping.acc_norm` / `mapping.satu_acc` | `1.0` / `4.0` | `9.81` / `30.0` | 前者用于比力读数转换，后者是原始读数的逐轴阈值 |
| `mapping.satu_gyro` / `check_satu` | `35.0` / `true` | `35.0` / `true` | 陀螺仪阈值与是否检查饱和 |
| `mapping.gyr_cov_output` / `mapping.acc_cov_output` | `1000 / 500` | `1000 / 500` | 预测时角速度、比力的过程噪声 |
| `mapping.imu_meas_omg_cov` / `mapping.imu_meas_acc_cov` | `0.1 / 0.1` | `0.1 / 0.1` | IMU 更新的测量噪声对角项 |
| `mapping.lidar_meas_cov` | `0.01` | `0.001` | 雷达更新标量，参与增益计算 |
| `mapping.plane_thr` / `mapping.match_s` | `0.1 / 81` | `0.1 / 81` | 控制局部平面与当前点匹配的两道门限 |
| `point_filter_num` / `filter_size_surf` | `8 / 0.5` | `8 / 0.5` | 控制预处理抽取与体素降采样 |
| `mapping.ivox_grid_resolution` / `filter_size_map` | `0.5 / 0.5` | `0.5 / 0.5` | iVox 体素尺寸与地图增量加点的筛选尺度 |
| `mapping.extrinsic_T` | `[-0.011, -0.02329, 0.04412]` | `[0, 0, 0]` | 固定 LiDAR 到 IMU 的平移，单位米。两套外参旋转均为单位阵 |
| `odometry.publish_odometry_without_downsample` | `true` | `true` | 允许在成功更新的雷达时间组处发布里程计，频率由实际更新决定 |

[实机参数](../src/rm_sentry_nav/pb2025_nav_bringup/config/reality/nav2_params.yaml#L13) · [仿真参数](../src/rm_sentry_nav/pb2025_nav_bringup/config/simulation/nav2_params.yaml#L9) · [里程计发布](../src/rm_sentry_nav/point_lio/src/laserMapping.cpp#L265)

### 13. 怎样把公式读回你的导航链路

Point-LIO 发布 `aft_mapped_to_init` 与 `cloud_registered`。原始里程计消息写的是 `camera_init` 到 `body`。导航用 `loam_interface` 将输出接到 `odom` 体系，再经 `sensor_scan_generation` 为导航提供扫描点云、里程计和底盘 TF。两套设置均关闭了 Point-LIO 的 `prior_pcd.enable`，全局定位入口的 `small_gicp_relocalization` 负责先验 PCD 对齐，提供 `map → odom`。[原始里程计发布](../src/rm_sentry_nav/point_lio/src/laserMapping.cpp#L265) · [导航接口](../src/rm_sentry_nav/pb2025_nav_bringup/launch/navigation_launch.py#L143) · [全局定位](../src/rm_sentry_nav/pb2025_nav_bringup/launch/localization_launch.py#L165)

- **跟一个雷达点。** 记下它的 `curvature`，在主循环换成组时刻，再找 `pd2`、`z` 和 `h_x`。试着把第 5 节手算中的墙法向改成 $-x$。残差和对应雅可比同时翻号，最终位姿修正方向保持一致。
- **跟一个 IMU 轴。** 从 `gyro_z` 追到 `z_IMU(2)`。分别代入 `0.98 * satu_gyro` 和 `satu_gyro`，检查该轴是否参与 $PH^\top$。
- **做实机与仿真对照。** 静止时看两者的 IMU 加速度模长，核对 `acc_norm`。仿真额外查看 `velodyne_points` 的点内时间实际范围。再通过 `ros2 topic list -t` 找实际完整话题，查看里程计频率，并在 RViz 用 `odom` 观察转动时固定墙面是否稳定。切到 `map` 后再看全局地图与 `map → odom` 的对齐。

## 原始资料

- He、Xu、Chen、Kong、Yuan、Zhang（2023），*Point-LIO: Robust High-Bandwidth Light Detection and Ranging Inertial Odometry*。建议依次读第 4.2 节的状态与观测、第 4.3 节的 EKF、Algorithm 1 和第 5.1 节的实现细节。[Wiley 论文](https://doi.org/10.1002/aisy.202200459) · [Wiley PDF](https://advanced.onlinelibrary.wiley.com/doi/pdfdirect/10.1002/aisy.202200459) · [作者 PDF](https://chennan.site/files/AIS-Point.pdf#page=4)
- HKU-MaRS 官方仓库的 README 包含时间同步、每点时间、IMU 量程和外参的配套说明。[官方 Point-LIO](https://github.com/hku-mars/Point-LIO)
