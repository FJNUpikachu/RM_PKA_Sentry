# RM_PKA_Sentry — Loopback 仿真部署与行为树联调指南

本分支（`liu`）已同步至最新 **PKA 2027 导航栈**（`ThetaStarPlanner + pb_minco/MincoSmoother + hero_mpc_controller::HeroMpcController + small_point_lio + BackUpFreeSpace`），在保持 `RM_PKA_Sentry` 原有 Gazebo / 实车导航栈完全解耦不变的前提下，完成了 **Loopback 轻量 2D 仿真** 对接、独立 3D 哨兵 URDF 适配，以及基于 `RMUC_LEFT` 演进的 **拴绳/自由多圈 LOS 追击 + 脱战赴敌最后坐标扫描返回 + 虚拟相机扫描 + RM 2027 战亡挂起自动复活（`0x020D` ↔ `0x0120`）** 闭环测试套件，全程无需连接实车串口即可完成本地全链路联调。

> 更多细节与 RViz 图例可同步查阅：[Loopback 仿真与行为树联调使用说明](./COD仿真与行为树联调使用说明.md)

---
****************

1. WSL的Groot2因为虚拟机不允许试用（不能监控20个节点以上的行为树），Groot1不适配当前的行为树，可以在宿主机用Groot2在端口1667监控

2. Loopback仿真默认不打开串口通信，需要自己发信息模拟裁判系统/敌方车辆

cd ~/Sentry_2027/RM_PKA_Sentry
LIBGL_ALWAYS_SOFTWARE=0 GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA bash run_sim.sh

****************


## 一、推荐工作区目录布局

将独立仿真仓库 `COD_loopback_sim` 与本仓库 `RM_PKA_Sentry` 放在同一父目录下（如 `~/Sentry_2027/`）：

```text
~/Sentry_2027/
├── COD_loopback_sim/                  # 独立 Pixi (Python 3.11 + RoboStack Humble) 轻量 2D 仿真端
│   ├── pixi.toml                      # 已配置 linux-64 与 sim-pka 任务
│   └── nav2_loopback_sim/
│       ├── launch/pka_loopback_sim_launch.py  # 仅起 map_server + loopback_simulator
│       └── maps/rmuc_2027_01.{yaml,pgm}       # RMUC 2027 含双方堡垒栅格图（默认；另保留无堡垒版 rmuc_2027 及 rmul_2027 等）
└── RM_PKA_Sentry/                     # 系统 /opt/ros/humble (Python 3.10) 导航与行为树工作区
    ├── run_loopback.sh                # 一键联合启动 Loopback 仿真 + PKA 导航 + 2027 行为树（默认 --rmuc；加 --rmul 切联盟赛模式）
    ├── loopback_sim/                  # 解耦的 Loopback 导航参数、Launch、RViz 与启动脚本
    │   └── run_pka_loopback_nav.sh    # 单独启动 PKA 导航栈 + RViz2
    └── loopback_BT_sim/               # 2027 行为树仿真测试套件（仅保留 RMUC_2027 与 RMUL_2027）
        ├── RMUC_2027/                 # RMUC_2027.xml（前哨存活左路拴绳 / 前哨倒切自由追击 + 2027 战亡复活）
        │   ├── run_bt.sh              # 启动 RMUC_2027 行为树
        │   ├── run_referee.sh         # 启动 RMUC 裁判系统闭环模拟控制台 (pub_referee.py)
        │   └── run_enemy.sh           # 启动 RMUC 模拟敌车与虚拟相机控制台 (sim_enemy.py)
        └── RMUL_2027/                 # RMUL_2027.xml（中心绿框巡逻 + 低血<20%及复活/虚弱赴补给点解虚弱且hp>90% + x<=7.75 围栏追击）
            ├── run_bt.sh              # 启动 RMUL_2027 行为树
            ├── run_referee.sh         # 启动 RMUL 裁判系统闭环模拟控制台 (pub_referee.py)
            └── run_enemy.sh           # 启动 RMUL 模拟敌车与虚拟相机控制台 (sim_enemy.py)
```

---

## 二、Loopback 仿真部署与构建方法

### 1. 安装 Pixi（如尚未安装）
```bash
curl -fsSL https://pixi.sh/install.sh | bash
source ~/.bashrc
pixi --version
```

### 2. 克隆 Loopback 仿真仓库
```bash
mkdir -p ~/Sentry_2027 && cd ~/Sentry_2027
git clone https://github.com/qza36/COD_loopback_sim.git
cd COD_loopback_sim
```

### 3. Linux / WSL2 平台与 PKA 对接配置
上游仿真仓库默认仅启用 `osx-arm64`，在 Linux / WSL2（`x86_64`）上对接 `RM_PKA_Sentry` 前按以下 3 步配置：

1. **编辑 `COD_loopback_sim/pixi.toml`**，加入 `"linux-64"` 平台及固定 FastRTPS 的 `sim-pka` 任务：
   ```toml
   platforms = ["osx-arm64", "linux-64"]

   [feature.build.target.unix.tasks]
   build = "colcon build --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON"
   sim = { cmd = "bash -c 'source install/setup.bash && ros2 launch nav2_loopback_sim tb3_loopback_simulation_launch.py \"$@\"' _", depends-on = ["build"] }
   sim-pka = { cmd = "bash -c 'export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp} && source install/setup.bash && ros2 launch nav2_loopback_sim pka_loopback_sim_launch.py \"$@\"' _", depends-on = ["build"] }
   ```
2. **拷贝赛场地图至 Loopback 仿真地图目录**（也可启动时直接传绝对路径 `map:=/path/to/rmuc_2027.yaml`）：
   ```bash
   cp ~/Sentry_2027/RM_PKA_Sentry/src/rm_sentry_nav/pb2025_nav_bringup/map/simulation/rmuc_2027.{yaml,pgm} \
      ~/Sentry_2027/COD_loopback_sim/nav2_loopback_sim/maps/
   ```
3. **准备 PKA 专用启动文件**：在 `COD_loopback_sim/nav2_loopback_sim/launch/` 下放置 `pka_loopback_sim_launch.py`，仅启动 `map_server`、`lifecycle_manager` 与 `loopback_simulator`（参数设置 `base_frame_id:=base_footprint`、`scan_frame_id:=front_rplidar_a2`），把导航控制权完整交给 `RM_PKA_Sentry`。

### 4. 安装 Pixi 依赖并编译 Loopback 仿真
```bash
cd ~/Sentry_2027/COD_loopback_sim
pixi install
pixi run build
```
> **构建注意**：
> - **切勿使用 `--symlink-install`**（会导致 `nav2_loopback_sim` 安装异常）；
> - 切勿在 `nav2_loopback_sim/launch/` 目录下遗留 `__pycache__/`；
> - `pixi run sim` / `pixi run sim-pka` 已配置 `depends-on = ["build"]`，每次启动会自动增量编译。

### 5. 编译 `RM_PKA_Sentry`（首次部署需先构建 `acados v0.5.4`）
```bash
cd ~/Sentry_2027/RM_PKA_Sentry
source /opt/ros/humble/setup.bash

# 首次部署或重新编译 hero_mpc_controller 时，构建 acados v0.5.4（详见 docs/HERO_HYBRID_MINCO_MPC_INTEGRATION.md）：
mkdir -p build/hero_deps
git clone --depth 1 --branch v0.5.4 https://github.com/acados/acados.git build/hero_deps/acados
git -C build/hero_deps/acados submodule update --init --depth 1 external/blasfeo external/hpipm
cmake -S build/hero_deps/acados -B build/hero_deps/acados-build \
  -DCMAKE_BUILD_TYPE=Release \
  -DBLASFEO_PATH="$PWD/build/hero_deps/acados/external/blasfeo" \
  -DCMAKE_INSTALL_PREFIX="$PWD/build/hero_deps/acados-install"
cmake --build build/hero_deps/acados-build -j 4 && cmake --install build/hero_deps/acados-build

# 编译导航栈核心包（含 MINCO + HERO MPC + small_point_lio）：
colcon build --packages-select interfaces pb_nav2_plugins pb_minco_smoother hero_mpc_controller pb2025_nav_bringup \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DACADOS_INSTALL_DIR="$PWD/build/hero_deps/acados-install"

# 仅改动消息或行为树（含 XML 修改）时：
colcon build --packages-select rm_interfaces rm_behavior_tree
```

---

## 三、快速开始：一键联合启动（推荐）

如果希望在**单个终端**同时拉起 **Loopback 仿真 + PKA 导航栈（RViz2）+ 左路追击测试版行为树**，直接执行根目录脚本：

```bash
cd ~/Sentry_2027/RM_PKA_Sentry
bash run_loopback.sh
```

- **常用可选参数**：
  ```bash
  bash run_loopback.sh --rmuc           # RMUC 2027 模式（默认：map:=rmuc_2027_01 + style:=RMUC_2027，含双方堡垒，前哨存活左路拴绳 / 前哨倒切自由追击）
  bash run_loopback.sh --rmul           # RMUL 2027 模式（map:=rmul_2027 + style:=RMUL_2027，中心绿框巡逻 + 无补弹 + 低血/复活/虚弱回补至hp>90%且解虚弱 + x<=7.75 围栏追击）
  bash run_loopback.sh --map rmuc_2027 --style RMUC_2027   # 如需切回无堡垒版 RMUC 2027 地图
  bash run_loopback.sh --no-rviz        # 无头模式（不启动 RViz2）
  bash run_loopback.sh --all-logs       # 前台同时滚动 Loopback / NAV / BT 三路日志
  bash run_loopback.sh --quiet          # 仅写日志至 log/loopback_pursuit/latest/
  bash run_loopback.sh --help           # 查看全部参数
  ```
- 脚本会自动隔离系统 ROS 2 与 Pixi 环境、按就绪顺序依次拉起三路模块；**按 `Ctrl+C` 或直接关闭 RViz2 窗口**即可自动回收全部进程。
- 拉起后：
  1. 在 RViz2 顶部点击 **`2D Pose Estimate`** 设定哨兵初始位姿；
  2. 新开终端启动 **裁判系统模拟**（见第 6 节）和 **敌车模拟**（见第 7 节）。

---

## 四、分终端手动启动全部模块（5 个终端完整指令）

如需分别观察或单独重启某个模块，按以下顺序打开终端执行：

### 1. 开启 Loopback 仿真（终端 1 — Pixi 环境）
```bash
cd ~/Sentry_2027/COD_loopback_sim
pixi run sim-pka map:=rmuc_2027_01
```
- `map:=...` 支持传地图名（如 `rmuc_2027_01`、`rmuc_2027`、`rmul_2027`、`rmuc_2025`、`rmul_2025`）、`.yaml` 文件名或绝对路径。
- 负责启动 `map_server` 与 `loopback_simulator`，对外提供 `/map`、`/clock`、`/scan`、`/odom` 及 TF。
- 若需单独运行 Loopback 原生自带 TB3 演示，可执行 `pixi run sim map:=rmuc_2027_01`。

### 2. 开启 PKA 导航栈与 RViz2（终端 2 — 系统 ROS 2 Humble）
```bash
cd ~/Sentry_2027/RM_PKA_Sentry
bash loopback_sim/run_pka_loopback_nav.sh
```
- 支持附加参数，例如无头启动：`bash loopback_sim/run_pka_loopback_nav.sh use_rviz:=False`。
- **必做操作**：RViz2 窗口弹出后，先点击顶部工具栏 **`2D Pose Estimate`**，在地图空旷区域点击并拖拽设定哨兵初始位姿；下发位姿后 `loopback_simulator` 才开始发布 `map -> odom` TF 与虚拟激光 `/scan`，Nav2 随即进入 `active` 状态。

### 3. 开启行为树与 Groot2 监控（终端 3）
在 `RM_PKA_Sentry` 根目录下按需启动对应行为树：

| 行为树版本 | 对应 XML | 启动指令 | 功能说明 |
| :--- | :--- | :--- | :--- |
| **RMUC 2027 融合追击版（默认）** | `RMUC_2027.xml` | `bash loopback_BT_sim/RMUC_2027/run_bt.sh` | **单树按前哨站自动切换（适配 `rmuc_2027` 地图）**：前哨存活走左路 `(3.5, 5.0)` 固定锚点拴绳追击（失锁 `3.5 m` 拴绳内探查 + `1.5 s` 扫描回左锚）；前哨被毁自动切自由追击（`anchor_pose="self"` 自身动态拴绳 + 失锁赴敌最后坐标扫描 `1.5 s` 返回失锁瞬间自身坐标 + `HoldPosition` 待命）；保留低血/弹撤回补给区 `(-2.8, -6.0)`、姿态切换与 2027 战亡复活 |
| **RMUL 2027 联盟赛版** | `RMUL_2027.xml` | `bash loopback_BT_sim/RMUL_2027/run_bt.sh` | **3V3 联盟赛策略（对齐 RMUL 2027 V1.0.0 规则）**：赛前/赛后始终回原点 `(0, 0)`；开赛直占场地中心控制区 `(4.78, -3.0)` 后沿绿框四角闭环巡逻；**已删除补弹行为**（局内不可增弹），血量 `<20%`、战亡自动复活后（20% 血 + 虚弱）或任意时刻处于虚弱状态（`is_weakened=true`）均强制前往补给点 `(0, 0)`，直至检测到补给区 RFID 解除虚弱且 `hp > 90%`（`>360`）才重新出发；接入中心 `3.0 m` 拴绳追击 + 失锁 `1.5 s` 探查回归，并以 `x <= 7.75` 半平面围栏禁止进入敌方补给区半场 |

- **Windows 宿主机 Groot2 实时监控**：打开 Groot2 → **Monitor** → 地址填 `localhost`，端口填 **`1667`** → Connect。

### 4. 开启裁判系统模拟控制台（终端 4）
与终端 3 所选行为树匹配启动对应的裁判模拟器（默认 5 Hz 持续发布并进入交互控制台）：

```bash
cd ~/Sentry_2027/RM_PKA_Sentry

# RMUC 2027（含前哨切换、姿态、RM 2027 0x020D <-> 0x0120 战亡自动复活闭环结算）：
bash loopback_BT_sim/RMUC_2027/run_referee.sh

# RMUL 2027（无补弹；含低血 <20% 回补、自动复活 20% 血+虚弱及补给区踩卡解虚弱闭环）：
bash loopback_BT_sim/RMUL_2027/run_referee.sh
```

#### 控制台常用预设与交互指令（直接输入回车）
- **RMUC 2027 常用预设**：`pregame`（未开赛回起点）、`attack`（默认开赛满血左路拴绳）、`battle`（交战中血 Defend）、`fortress_pose`（堡垒 RFID Attack）、`outpost_down`（前哨被毁自动切自由追击模式）、`low_hp`（低血撤回补给区）、`supplying`（补给区滞回回血）、`low_bullet`（低弹撤回补给区）。
- **RMUL 2027 常用预设**：`pregame`、`attack`（占领中心并绿框巡逻）、`low_hp`（`hp=70<20%` 回补）、`weakened`（满血虚弱强制回补）、`revived_weak`（`hp=80+虚弱` 刚复活状态）、`supplying_hp`（`hp=360` 恰好 `90%` 仍停留）、`recovered`（`hp=380>90%` 且虚弱已解重返中心）、`dead_countdown`（5s 自动复活为 `80 HP + 虚弱`）、`endgame`；支持 `weakened <0|1>`、`supply 1`（自动解虚弱）、`revive [血量]`、`heal <0|1>`（25%/s 自动回血）。
- **2027 战亡挂起与自动复活闭环预设**：
  - `kill [秒数]`：立即模拟阵亡（`hp=0`）并开启免费复活读秒（默认 `8 s`），行为树立刻取消导航并锁零速，读秒结束后自动发 `0x0120 bit0=1` 免费复活并由模拟裁判结算恢复血量；
  - `dead_countdown` / `dead_free` / `dead_instant_endgame` / `dead_instant_crisis` / `dead_no_gold`（后三项为 RMUC 立即买活策略验证）。
- **单项字段修改**：
  ```text
  hp 180          # 修改血量 (0~400)
  bullet 40       # 修改发弹量
  outpost 0       # 修改前哨站血量 (RMUC: 0 切自由追击, >0 左路固定锚点)
  supply 1        # 修改补给区 RFID (0/1)
  fortress 1      # 修改堡垒 RFID (0/1, RMUC)
  battling 1      # 修改交战状态 (0/1, RMUC)
  game 4          # 修改比赛阶段 (4=比赛中, 0=未开始, 5=结算)
  gold 300        # 修改队伍金币 (0x0208, RMUC)
  cost 100        # 修改立即复活花费 (0x020D, RMUC)
  remain 90       # 修改比赛剩余时间秒数
  base 4500       # 修改基地血量
  revive_hp 150   # 设置复活恢复血量
  show / status / help / q
  ```
- **非交互命令行示例**：
  ```bash
  bash loopback_BT_sim/RMUC_2027/run_referee.sh --preset dead_instant_endgame --rate 10 --no-interactive
  bash loopback_BT_sim/RMUL_2027/run_referee.sh --preset attack --rate 10 --no-interactive
  ```

### 5. 开启敌车模拟与虚拟云台相机感知控制台（终端 5）
```bash
cd ~/Sentry_2027/RM_PKA_Sentry
bash loopback_BT_sim/RMUC_2027/run_enemy.sh    # 对应 rmuc_2027_01 / rmuc_2027 地图与 RMUC_2027.xml
bash loopback_BT_sim/RMUL_2027/run_enemy.sh    # 对应 rmul_2027 地图与 RMUL_2027.xml
```
该脚本**默认开启 `camera` 虚拟相机感知模式**（以 20 Hz 运行，模拟 PKA 实车「下位机云台 360° 旋转扫描 + 自瞄发现即锁头」逻辑）：
- 订阅 `/map` 栅格地图与哨兵 TF，无目标时云台按 `2.0 rad/s` 自动 360° 旋转扫描，同步发布 `/sim_gimbal/yaw` 驱动 RViz 哨兵 3D 云台模型转动；
- 仅当敌车同时满足 **距离 ≤ `8.0 m` + 位于云台当前 `57.3°` 视锥内 + `/map` 墙体射线无遮挡（LOS）** 时，才锁定敌车、叠加 PnP 测距噪声并发布 `/tracker/target`（墙后或视野外的敌车不会暴露坐标，丢失后凝视 `1.0 s` 再恢复扫描）；
- 在 `/sim_enemy/marker` 中实时绘制被墙体截断的 **57° 相机视锥扇形**（青蓝=扫描 / 翠绿=锁定 / 琥珀黄=凝视）与敌车可见性标签（`LOCKED` / `HIDDEN:OCCLUDED` / `HIDDEN:OUT_OF_FOV` / `HIDDEN:OUT_OF_RANGE`），并监听 RViz2 的 `/clicked_point`。

#### 控制台常用预设与操控方式
- **内置预设（在 `ENEMY>` 输入回车）**：
  - `auto_demo`：**一键自动串行演示 6 阶段相机扫描发现、绕墙锁头、掩体失锁与追击场景**；
  - `near_left`（左路近敌）、`behind_wall`（掩体后盲区藏敌 `(7.5, 3.5)`，验证隔墙不穿墙追击）、`patrol_left`（6 航点绕墙巡逻验证锁头跟随与拐角重捕）、`tether_pull`（拉满 3.5 m 拴绳截断）、`corner_los`（北远隧道隔墙侧翼验证 LOS 绕墙）、`out_of_range`（超 6.0 m 警戒距忽略）、`flicker`（间歇丢帧验证 1.0 s 凝视与丢帧容忍）、`ignore_eng`（`id=2` 工程豁免）、`near_center`（中路发现与追击）、`clear`（清除目标恢复扫描）。
- **手动与虚拟相机调参命令**：
  ```text
  pos 2.0 5.0          # 放置静态敌车到 (2.0, 5.0)
  pos 2.5 5.0 2        # 放置静态敌车并指定 id="2"
  walk 4.0 6.95 0.8    # 以 0.8 m/s 平滑移动到 (4.0, 6.95)
  id 3                 # 修改敌车 ID
  click teleport|walk  # RViz 点击放敌时瞬移（默认）或平滑走过去
  sensor camera|god    # 热切换 [虚拟相机扫描发现模式(默认)] 与 [全知上帝直发模式]
  fov 57.3             # 修改相机水平视场角度数 (默认 57.3°)
  range 8.0            # 修改相机最大有效视距 m (默认 8.0)
  scan 2.0             # 修改云台 360° 扫描角速度 rad/s (设 0 可暂停云台旋转)
  noise 0.03           # 修改相机测距噪声标准差 m (设 0 关闭噪声)
  show / help / q
  ```
- **RViz2 鼠标点击放敌**：点击 RViz2 顶部工具栏 **`Publish Point`**，在地图掩体后或视野外左键点击即可放置敌车，直观观察蓝色视锥扫到敌车瞬间变绿锁头并触发追击。
- **命令行参数示例**：
  ```bash
  bash loopback_BT_sim/RMUC_2027/run_enemy.sh --preset auto_demo
  bash loopback_BT_sim/RMUL_2027/run_enemy.sh --preset auto_demo
  bash loopback_BT_sim/RMUC_2027/run_enemy.sh --god --preset near_left   # 切换回全知上帝直发模式
  bash loopback_BT_sim/RMUL_2027/run_enemy.sh --fov 60 --max-range 9.0 --scan-speed 2.5
  ```

---

## 五、常见问题排查

1. **Nav2 启动后哨兵不动 / 不规划路径**：确认已在 RViz2 中点击过 **`2D Pose Estimate`** 设定初始位姿，且 Loopback 仿真端已正常发布 `/map` 与 `/scan`。
2. **修改行为树 `.xml` 或 C++ 插件后未生效**：必须重新编译再重启行为树：
   ```bash
   cd ~/Sentry_2027/RM_PKA_Sentry && source /opt/ros/humble/setup.bash
   colcon build --packages-select rm_behavior_tree
   ```
3. **WSL2 跨终端收不到 ROS 2 话题**：
   - 确认所有终端统一使用 `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`（各脚本已默认设置）；
   - 若宿主机开启了 **VPN TUN 模式**（`ip route` 出现 `default via 198.18.x.x`），可能截流 FastRTPS 组播，请关闭 TUN 模式，或通过 `FASTRTPS_DEFAULT_PROFILES_FILE` 绑定宿主机局域网网卡 / SHM 传输。
4. **原版 Gazebo 仿真启动（如需使用，与 Loopback 互不干扰）**：
   ```bash
   cd ~/Sentry_2027/RM_PKA_Sentry
   MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA MESA_GL_VERSION_OVERRIDE=4.5 MESA_GLSL_VERSION_OVERRIDE=450 ./run_sim.sh
   ```
