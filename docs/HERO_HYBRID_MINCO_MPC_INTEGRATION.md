# HERO Hybrid、MINCO 和 MPC 接入

## 改动范围

实机和单机仿真沿用原有 Nav2 启动链、导航目标和恢复逻辑。接入点位于全局规划、轨迹优化和底盘速度控制。接入基线为 HERO 提交 `d96408c3de28311585756b8d55f96549010c7285`，Hybrid 使用 ROS 2 Humble 的 `nav2_smac_planner` 插件。

```mermaid
flowchart LR
    A["NavigateToPose"] --> B["SmacPlannerHybrid"]
    B --> C["MincoSmoother"]
    C -->|"分段多项式与 ROS 时间"| D["HeroMpcController"]
    D --> E["velocity_smoother"]
    E --> F["fake_vel_transform"]
    F --> G["实机串口或 Gazebo 底盘"]
    H["现有代价地图"] --> B
    H --> C
```

箭头描述配置目标。速度方向、消息频率和停止时延均需在后续运行中确认。

## 规划与跟踪

Hybrid 使用 `DUBIN` 搜索模式，将车头朝向纳入搜索，并沿满足最小转弯半径的弧线扩展。对可以横移的全向底盘，这可能让横移入位和斜向进门绕路。`enable_yaw_tracking: false` 时，搜索路径的朝向也不能直接作为实际车身通过姿态的保证。建议用同一组窄门、直角弯和横移入位目标对比旧配置。

两套配置以 `SmacHybrid` 为默认规划器。`motion_model_for_search` 为 `DUBIN`，`minimum_turning_radius` 为 `0.20 m`，`angle_quantization_bins` 为 `72`。转弯半径是本次选定的初始调参值，实际可通过性需在实地确认。DUBIN 搜索不生成倒车原语，因此 `reverse_penalty` 在此模式下不承担倒车约束。

`MincoSmoother` 从 `global_costmap/costmap_raw` 对应的现有代价地图建立局部 ESDF 快照，并使用 `odometry` 辅助轨迹接续。行为树在 `SmoothPath` 阶段要求 Nav2 检查平滑路径的碰撞，并保留原恢复分支。ESDF 缺失或优化失败时，平滑动作失败，由现有恢复逻辑处理。此检查发生在平滑时，突然出现的障碍依赖地图更新和重规划，端到端响应仍需验证。

轨迹默认发布到 `/smoother_server/minco_polynomial_trajectory`，使用相对话题配置以兼容启动命名空间。消息类型为 `interfaces/msg/MincoTrajectory`，包含 ROS 起始时刻、各段持续秒数以及每段按 `x`、`y` 顺序存储的五次多项式系数，每轴六项，从高次到低次。发布与订阅使用可靠 QoS、深度 1。MPC 在 `map` 中采样参考，要求轨迹和当前 `FollowPath` 路径的头时间戳一致。轨迹缺失、过期、坐标变换失败或求解失败时返回零速。进程实际收到取消、多久平滑至零速及硬件执行延迟需后续验证。

HERO 接口包的许可证字段为 `TODO`，公开源码中的该字段保留，正式分发前应核对授权范围。

## 速度与下位机边界

控制器通过 Nav2 Controller 插件接口返回 `TwistStamped`。Humble 的控制服务器发布 `Twist`，下游沿用 `cmd_vel_controller → velocity_smoother → cmd_vel_nav2_result → fake_vel_transform → cmd_vel`。MPC 使用 Nav2 控制器传入的 costmap 车体位姿，将 `map` 中的速度转换到相应的 fake base 轴。实机使用 `base_link_fake`，仿真使用 `gimbal_yaw_fake`。随后 `fake_vel_transform` 执行原有平移速度转换，并按现有旋转策略设置底盘 `angular.z`。在这个边界外预先转成实车轴会重复旋转，Hybrid 搜索的朝向也不会直接接管底盘旋转。

原实机 `GoalApproachController` 仍可作为回退插件。默认 HERO 路径直接选择 `HeroMpc`，终点接近时由轨迹的零终速和 MPC 跟踪决定速度。

### 下位机接口

串口继续订阅 `cmd_vel` 的 `geometry_msgs/msg/Twist`。协议、字段和云台消息沿用原实现。MPC 不开启独立速度发布。

## 文件与启动

| 文件或目录 | 内容 |
| --- | --- |
| `src/rm_sentry_nav/hero_mpc_controller/` | HERO 控制器、acados 求解封装和生成源码。 |
| `src/rm_sentry_nav/pb_minco_smoother/` | MINCO 平滑器、Costmap ESDF 和独立配置样例。 |
| `src/rm_sentry_nav/interfaces/` | 控制器和平滑器所需的 `MincoTrajectory` 和 `NavOutput` 接口。 |
| `src/rm_sentry_nav/pb2025_nav_bringup/config/{reality,simulation}/nav2_params.yaml` | 两套插件配置、回退选项和输入输出配置。 |
| `src/rm_sentry_nav/pb2025_nav_bringup/behavior_trees/` | 单目标和多目标树插入 `SmoothPath`。 |
| `src/rm_sentry_nav/pb2025_nav_bringup/package.xml` | 新增运行依赖。 |

原有 launch 入口和内容沿用。实机行为树路径由固定的部署机绝对路径改为从已安装的 `pb2025_nav_bringup` 包解析，使两个入口都能加载仓库中的行为树。

- 实机由操作者先运行 `bash build_vision.sh`，再在另一个终端运行 `bash build_nav.sh`。控制循环参数为 50 Hz，速度平滑仍为 30 Hz。原组合为 `SmacPlanner2D` 和外层终点接近控制包装的 MPPI。
- 仿真由操作者先运行 `bash run_sim.sh`，再在另一个终端运行 `bash sim_nav.sh`。控制循环和速度平滑参数均为 20 Hz。原组合为 `ThetaStarPlanner` 和 `OmniPidPursuitController`。Gazebo 底盘模型沿用原配置。

## 回退

恢复旧组合时，将两个行为树恢复成 `ComputePathToPose` 或 `ComputePathThroughPoses` 直接写 `{path}`，移除规划后的 `SmoothPath`，跟踪节点继续读 `{path}`。实机将规划器 ID 改为 `Smac2DFallback`、控制器 ID 改为 `GoalApproach`。仿真分别改为 `ThetaStarFallback`、`OmniPidPursuit`。两套 YAML 都保留了对应的插件参数。两个环境共用行为树文件，需要分别运行旧组合时可为各自配置引用的树使用不同文件。

## 编译

acados 使用 `v0.5.4`。其 Git 子模块只需初始化该版本固定的 BLASFEO 和 HPIPM。构建目录位于仓库的 `build/` 下，可通过 `-DACADOS_INSTALL_DIR` 指定已有安装。

```bash
mkdir -p build/hero_deps
git clone --depth 1 --branch v0.5.4 https://github.com/acados/acados.git build/hero_deps/acados
git -C build/hero_deps/acados submodule update --init external/blasfeo external/hpipm
cmake -S build/hero_deps/acados -B build/hero_deps/acados-build \
  -DCMAKE_BUILD_TYPE=Release \
  -DBLASFEO_PATH="$PWD/build/hero_deps/acados/external/blasfeo" \
  -DCMAKE_INSTALL_PREFIX="$PWD/build/hero_deps/acados-install"
cmake --build build/hero_deps/acados-build -j 2
cmake --install build/hero_deps/acados-build
source /opt/ros/humble/setup.bash
export MAKEFLAGS=-j2
export CMAKE_BUILD_PARALLEL_LEVEL=2
colcon build --symlink-install --parallel-workers 2 --cmake-args \
  -DCMAKE_BUILD_TYPE=Release -DACADOS_INSTALL_DIR="$PWD/build/hero_deps/acados-install"
```

WSL Ubuntu 22.04 / ROS 2 Humble 全仓编译退出码为 `0`，共 **47 个包完成，0 个包失败**。新增的 `interfaces`、`pb_minco_smoother`、`hero_mpc_controller` 及修改后的 `pb2025_nav_bringup` 均完成。日志在 `build/hero-integration-final.log`。三个包产生编译警告。仓库原有的可选大华 SDK 目标按默认设置关闭，`colcon` 仍处理了该包；本次没有传入排除包的选项。未启动实机、仿真、ROS 节点或 launch。

## 后续运行验证

- 分别用不同车头朝向验证前进、横移和角速度方向，包括 Gazebo 麦轮底盘。
- 检查取消任务、轨迹超时、求解失败和障碍突然出现时，下游多久收到减速或零速指令。
- 检查终点减速和停稳行为，并验证 `enable_yaw_tracking: false` 下车身朝向是否满足任务。
- 分别测量控制回调、平滑后话题和实机串口发送的频率与延迟。现有实机速度平滑器配置为 30 Hz，仿真为 20 Hz。
- 在实机和仿真用同一组代表性目标比较 HERO 与旧配置的路径长度、通过性和停止表现。
