# pka_sentry_test 导航迁移计划

状态：用户已确认方案 A，并确认全部以 `main` 的 `8ac2b4c` 为准。执行基于当前 `instability` 工作树。

## 概述

将 `wentzhao/pka_sentry_test` 的上游提交 `8ac2b4c3141f1ffe5119eeb4d6bef22b387d7150` 接入 `/home/whiteink/RM_PKA_Sentry_2027`。仿真、实机各自使用与其传感器和底盘匹配的参数。`small_gicp_relocalization` 默认关闭，保留源码和可选入口。

- 仿真切换到参考项目的 Gazebo Classic 和 `mbot` 场地、传感器及底盘模型，尽可能复现其导航路径。
- 仿真按参考仓库运行 `small_point_lio → ThetaStar → MINCO → HERO MPC`。实机采用相同计算链作为拟议方案，保留当前实机串口接口，需确认是否改为参考仓库实机 YAML 所写的 `Point-LIO → ThetaStar → SimpleSmoother → OmniPidPursuitController`。
- 建议计划分支名为 `feat/pka_navigation_migration`，仅作记录。执行基线为现有 `instability` 和未提交修改，是否另开分支遵循已确认的项目约定。

## 需求分析

1. 以参考仓库的实现和参数为迁移基线，逐项记录为本地硬件、构建和通信契约保留的差异。
2. 引入 Classic 仿真所需包及模型资源。以现有 `run_sim.sh` 和 `sim_nav.sh` 承接 Gazebo 与导航入口。保留 `Nav2 Goal` 和 RViz 调试入口。
3. 在仿真、实机导航和实车建图入口统一使用 `small_point_lio`。建图模式启用 PCD 累积，并通过 `map_save` 服务写出先验点云。
4. 两套启动默认不加载 `small_gicp` 节点或先验 PCD。启动后建立唯一的 `map → odom` 发布者。可选重定位必须互斥，并在请求重定位时检查 PCD。
5. 保持实机控制指令的现有话题、类型、坐标系和串口比例。保留现有版权声明和许可证文件。复用已有包名时做定点合并，避免 ROS 包名冲突。

依赖包括 ROS 2 Humble、Gazebo Classic 相关 `gazebo_ros` 包和插件编译依赖、Livox 驱动与对应消息头、Nav2 ThetaStar、MINCO 与 acados。当前 WSL 已装 `gazebo`、`libgazebo-dev` 和 `ros-humble-gazebo-ros-pkgs`，仍须检查实际构建依赖闭包。参考提交中的仿真和实机 YAML 不能相互替用。参考提交里的旧 Point-LIO 实现、`SimpleSmoother` 和 `OmniPidPursuitController` 仅作为历史迁移资料，不应回灌。当前导航、建图和重定位前的局部里程计统一使用 `small_point_lio`。

边界场景包括传感器迟到、Gazebo 实体生成失败、仿真暂停及时间回跳、实机未对齐初始姿态、重复 TF 发布以及 GICP 关闭时先验 PCD 不存在。蓄积的局部里程计误差将不再得到 GICP 校正。

## 技术设计

```mermaid
flowchart LR
    A[Gazebo Classic / mbot 传感器] --> C[small_point_lio]
    B[实机 MID-360 / IMU] --> C
    C --> D[坐标转换与底盘 TF]
    D --> E[地形分析与代价地图]
    F[默认 map 到 odom 初始对齐] --> E
    E --> G[ThetaStar → MINCO → HERO MPC]
    G --> H[速度平滑与基准帧转换]
    H --> I[Classic mbot cmd_vel]
    H --> J[实机串口 cmd_vel]
    B -. 传感器时序与外参待实机验证 .-> D
```

### 仿真环境、地图和初始姿态

引入参考提交的 `mbot_gazebo`、`mbot_description`、`mbot_gazebo_plugins` 及 `velodyne_gazebo_plugins`、`sentry_gazebo` 等依赖和需要的场地资源，先核对包依赖闭包、`model://`/STL 路径、出生点与地图原点。静态 `map → odom` 默认采用参考链路的初值约定，以实际地图、出生点和启动测试为准。`/mbot/velodyne_points`、`/mbot/imu/data` 与 `/mbot/cmd_vel` 接入参考模型。`run_sim.sh` 等待 Classic `/spawn_entity` 服务并确认场地及机器人生成成功，`sim_nav.sh` 根据当前 `/clock` 与传感器就绪启动导航。使用出生点、朝向、PGM YAML 原点和地图地标交叉核对，确认可采用静态单位变换。Gazebo Classic 没有 Ignition transport 分区，隔离测试须使用 Classic 的主服务 URI 和独立 ROS 域。

### 实机 MID-360 及 `map → odom`

使用仓库 `small_point_lio` 的 `LivoxCustomMsgAdapter` 及 Livox 驱动编译选项，保留 `livox/lidar`、`livox/imu`、`livox_frame` 和实机外参。保持真实点内时间及已标定的 IMU 量纲。Livox 点时间来自 `timebase + offset_time`，IMU 来自 `header.stamp`。用录包核对两个来源的时钟域、纪元、单调性与覆盖范围，验证 `HAVE_LIVOX_DRIVER` 确实启用，且前端能够收到至少 200 条静止 IMU 供重力初始化。实机 LIO 必须用首帧底盘在 `odom` 中的位姿建立原点，或按车体地图初始位姿与首帧 `odom → base_footprint` 的关系计算 `T_map_odom = T_map_base × inverse(T_odom_base)`。有已知固定起步位置时可采用明确的地图初值配置，单位变换只适用于起步位姿和两坐标原点确已对齐的场景。若实机初始位姿未提供，默认让 Nav2 等待已知初值，禁止悄悄套用仿真初值。默认关闭 GICP 的前提下，实机无法从任意未知起点自动定位或消除长期漂移。固定起点通过显式参数提供地图系启动位姿，运行时初始化可接收 `geometry_msgs/msg/PoseWithCovarianceStamped` 的 `initialpose` 并用同刻底盘 TF 计算变换。以实际可取得的 TF 时刻为准，暂不能同步时等待或报明原因。`slam`、`re_localization`、固定/手动初值发布为互斥模式，组合与非组合入口须遵循相同发布权。需要任意未知起点自动定位时，选择显式重启 GICP 或另加定位源属于单独决策。

### 算法和接口

- `small_point_lio` 延用 `aft_mapped_to_init` 和 `cloud_registered`，前端输出位姿为 IMU 参考。接口显式使用 `T_odom_lidar = T_odom_imu × T_imu_lidar` 适配现有 LiDAR 下游，再用 `T_lidar_base` 得到底盘位姿。配准点云已经在前端世界系，整体应用与位姿相同的世界系转换，验证外参只施加一次。仿真采用参考版整帧时间适配，实机以 Livox 真实点内时间处理。配对策略按实测输出时间戳决定，避免盲开精确同步导致实机饥饿。
- 插件层切换到参考 `ThetaStar → MINCO → HERO MPC`，采用按环境选取的参考参数。检查行为树插件 ID、规划帧、代价地图区域、轨迹 QoS、输出参考帧、速度上限和恢复节点。保留实机当前 `robot_radius: 0.4` 与既有硬件约束，仿真使用 mbot 车体尺寸。保留当前分支中明确要求的碰撞检查和串口接口兼容，并注明这与参考默认参数的差异。
- `cmd_vel_controller → cmd_vel_nav2_result → fake_vel_transform → cmd_vel` 保持单路。参考的 `/mbot/cmd_vel` 只用于新仿真。实机沿用当前 `geometry_msgs/msg/Twist` 和最终串口速度单位/比例。用前进、横移和不同航向验证只在正确的边界旋转一次。
- 参考 `minco_polynomial_trajectory` 消息以现有同名接口源码逐字段对照，复用兼容消息定义。涉及第三方源码时保留包级 license。`small_point_lio` 含 MIT 声明。对于新增且没有明确许可的资源或源码，先定位可复用原始上游或确认授权，记录来源与提交。

## 实施策略

1. 在现有工作树建立对照清单，记录上游文件和实际入口，保护用户此前修改。为参考仿真及接口登记许可证和构建依赖。
2. 在 `src/rm_sentry_nav/` 引入 `small_point_lio`，新增 Classic 包至合适的仿真目录。现有同名包采用差异审查后合并，独立 `build_mapping.sh` 所需定位包保留。仿真旧启动不再作为默认执行路径。
3. 修改 `pb2025_nav_bringup/launch/` 的仿真、实机和公共定位入口，按 `relocalization` 选择动态重定位或初始变换。锁定每个运行模式的唯一 TF 发布者。验证两种组合运行方式的行为一致。
4. 修改 `config/simulation/nav2_params.yaml`、`config/reality/nav2_params.yaml`、行为树及 RViz 订阅，使参考参数经过实际话题和实机坐标适配后生效。保持活动配置与实机底盘框架约定一致。
5. 编译全仓，按启动入口分别验证。逐项记录来源提交和路径、参考原值、本地生效值及改动原因，覆盖传感器标定、规划、速度、地图层、行为树、话题与 TF。记录实机启动位姿约定、可选 GICP 的开启方式和验证边界。

## 测试计划

- 用完整 `colcon build` 检查包名重复、Nav2 插件注册、Classic 插件、Livox CustomMsg 编译路径及 acados 依赖。解析 YAML 和行为树，核对插件 ID、参数实际读取和消息类型。
- 仿真测试同一 ROS 域中的 `/clock`、IMU、点云、里程计和 Classic 底盘命令，确认实体、RViz 与导航生命周期进入 active。分别检查暂停、后续恢复及退出。
- 在 RMUC 选起点到远端的可通行目标，优先复测经当前地图核实可通行的 `(21, 0)` 或同跨度目标。记录路径长度、action 结果、恢复次数、局部栅格中心、足迹、底盘 TF 和仿真真值。先核查 `/mbot/odom` 来自世界位姿还是轮积分，后者不能作为真值，应从 Gazebo 实体世界位姿采样。比较时对齐时间戳和初始坐标，分别报告位置误差 P95/最大值、局部栅格中心偏差及恢复前后表现。建议仿真验收以目标 `SUCCEEDED`、长路线定位误差 P95 ≤ 0.5 m、同刻栅格中心距导航车体帧 P95 ≤ 0.15 m 为基线，并附最大误差和样本数。
- 默认启动时验证没有 GICP 节点、没有 PCD 依赖、只有一个 `map → odom`。开启 GICP 后验证静态/初值发布者不参与，缺 PCD 时明确报错。验证 `mapping` 的独立入口仍可加载原包。
- 实机先用录包或静态检查验证 MID-360 输入、外参、地图初值和低速横移约定。实际车辆运动验证安排在授权的硬件测试中，记录硬件可用性和最终验证状态。

## 验收标准

- [ ] 仿真默认进入 Classic + `mbot` + `small_point_lio`，跨场地可通行目标完成，报告地图与车体对齐采样和误差。
- [ ] 实机导航默认生效的是 `small_point_lio` 和参考规划控制链路，MID-360 消息及标定经过核查，串口消息契约保持兼容。
- [ ] `small_gicp` 源码保留，仿真、实机默认关闭。地图坐标初值与 TF 发布权唯一，可选启动路径明确。
- [ ] 全仓编译通过，两套参数差异和实测范围可追溯。
- [ ] 用户确认本版迁移计划后开始编码。未知实机起点采用明确初始化契约，未经许可的资源单独记录。

## 独立审查处置

- accept 项 2 至 7。已补 IMU 到 LiDAR 契约、初始化接口与互斥、Livox 时间与录包、Classic 依赖和实体生成、同刻真值验收及参数溯源。
- escalate 项 1。参考明确存在仿真算法与实机配置差异，待确认实机算法组合。
- 无拒绝项。

## `task` 分支核对与来源决策

用户已确认方案 A，要求实机 YAML 一起修改，并指定 `task` 分支。历史核对时，远端 `task` 的上游快照使用 `Point-LIO → ThetaStar → SimpleSmoother → OmniPidPursuitController`，不包含方案 A 所选的 `small_point_lio`、`pb_minco_smoother` 和 `hero_mpc_controller`。`main` 的 `8ac2b4c3141f1ffe5119eeb4d6bef22b387d7150` 包含已审查的方案 A 实现。当前工作树已移除旧元包和旧仿真链，导航依赖由 `pb2025_nav_bringup` 直接声明。

待用户确认来源策略。建议保留已选方案 A，Classic 仿真器采用 `task`，三项导航实现和对应算法参数使用 `main`，实机继续单独适配；若要求全程仅取 `task`，则改按其子模块的实际导航链实施，替代此前已确认的算法组合。两种策略均保留 `small_gicp` 源码并默认关闭。确认来源前保持代码现状。

最终决策：用户确认方案 A，仿真器和导航全部采用 `main` 的 `8ac2b4c`；此前 `task` 来源比较仅为历史决策记录。
