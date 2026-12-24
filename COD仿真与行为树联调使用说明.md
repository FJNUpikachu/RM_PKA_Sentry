# COD Loopback 仿真与行为树联调使用说明

本文档说明如何从零获取与构建 **COD Loopback 轻量仿真本体**、对接 **RM_PKA_Sentry 导航栈**，并配合本仓库 `test/` 目录下的 **行为树启动脚本**、**裁判系统模拟控制台** 和 **敌方目标模拟脚本** 完成本地闭环测试（全程无需连接实车串口）。

---

## 一、COD Loopback 仿真本体获取与安装构建（前置步骤）

`COD_loopback_sim` 是独立仓库，基于 Pixi + RoboStack（ROS 2 Humble）提供轻量级 2D Loopback 仿真，建议克隆在与 `RM_PKA_Sentry` 同级的工作目录下（例如 `~/Sentry_2027/`）。

### 1. 安装 Pixi（如尚未安装）
```bash
curl -fsSL https://pixi.sh/install.sh | bash
# 安装完成后重新打开终端，或手动刷新环境变量：
source ~/.bashrc
pixi --version
```

### 2. 克隆 COD 仿真本体仓库
```bash
cd ~/Sentry_2027
git clone https://github.com/qza36/COD_loopback_sim.git
cd COD_loopback_sim
```

### 3. Linux / WSL2 与 PKA 双终端对接配置
上游仓库默认仅配置了 `osx-arm64` 平台，在 Linux / WSL2（`x86_64`）上与 `RM_PKA_Sentry` 双终端解耦联调前，按以下 3 步调整 `COD_loopback_sim`：

1. **编辑 `pixi.toml`**：在 `platforms` 中补上 `"linux-64"`，并添加供 PKA 对接的 `sim-pka` 任务（固定 FastRTPS 与系统 ROS 2 Humble 互通）：
   ```toml
   platforms = ["osx-arm64", "linux-64"]

   [feature.build.target.unix.tasks]
   build = "colcon build --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON"
   sim = { cmd = "bash -c 'source install/setup.bash && ros2 launch nav2_loopback_sim tb3_loopback_simulation_launch.py \"$@\"' _", depends-on = ["build"] }
   sim-pka = { cmd = "bash -c 'export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp} && source install/setup.bash && ros2 launch nav2_loopback_sim pka_loopback_sim_launch.py \"$@\"' _", depends-on = ["build"] }
   ```
2. **准备 PKA 专用启动文件与地图**：
   - 将赛场地图从本仓库复制至 `COD_loopback_sim/nav2_loopback_sim/maps/`（也可在启动时直接传绝对路径 `map:=/path/to/rmuc_2025.yaml`）：
     ```bash
     cp ~/Sentry_2027/RM_PKA_Sentry/src/rm_sentry_nav/pb2025_nav_bringup/map/simulation/rmuc_2025.{yaml,pgm} \
        ~/Sentry_2027/COD_loopback_sim/nav2_loopback_sim/maps/
     ```
   - 在 `COD_loopback_sim/nav2_loopback_sim/launch/` 下放置仅启动 `map_server` + `loopback_simulator`（`base_frame_id:=base_footprint`、`scan_frame_id:=front_rplidar_a2`）的 `pka_loopback_sim_launch.py`（若只测 COD 自带 TB3 示例，可直接用 `pixi run sim`）。

### 4. 安装依赖与编译构建
```bash
cd ~/Sentry_2027/COD_loopback_sim
pixi install
pixi run build
```
> **避坑提醒**：
> - **切勿使用 `--symlink-install`**（会导致 `nav2_loopback_sim` 编译/安装报错）；
> - 切勿在 `nav2_loopback_sim/launch/` 目录下遗留 `__pycache__/`，否则可能影响 launch 文件安装；
> - `pixi run sim` / `pixi run sim-pka` 内部已声明 `depends-on = ["build"]`，启动前会自动增量编译。

---

## 二、本仓库目录与环境说明

### 1. 相关目录结构
```text
RM_PKA_Sentry/
├── run_loopback_pursuit.sh            # 一键联合启动 COD 仿真 + PKA 导航(RViz2) + 左路追击测试版行为树
├── loopback_sim/                      # 独立解耦的 Loopback 仿真导航配置与一键启动脚本
│   ├── nav2_loopback_params.yaml      # Nav2 参数（ThetaStar + OmniPidPursuit + 2D LaserScan costmap）
│   ├── rm_sentry_loopback_nav_launch.py
│   ├── publish_static_joints.py       # 发布静态零位关节，替代缺失的 joint_state_publisher
│   ├── loopback_view.rviz             # RViz 配置（已预置 AttackPose、SimEnemy 显示与 PublishPoint 工具）
│   └── run_pka_loopback_nav.sh        # 启动 PKA 导航栈 + RViz
├── test/                              # 行为树、裁判系统与敌方模拟测试脚本
│   ├── LEFT/                          # RMUC_LEFT.xml（7 裁判话题，含 outpost_hp）
│   ├── RIGHT/                         # RMUC_RIGHT.xml（7 裁判话题，含 outpost_hp）
│   ├── FORTRESS/                      # RMUC_FORTRESS.xml（6 裁判话题，不含 outpost_hp）
│   └── LEFT_PURSUIT/                  # RMUC_LEFT_PURSUIT_TEST.xml（基于 LEFT 增强拴绳多圈 LOS 追击）
│       ├── run_bt.sh                  # 启动追击测试行为树
│       ├── run_referee.sh             # 启动裁判系统模拟（复用 LEFT/pub_referee.py）
│       ├── run_enemy.sh               # 启动敌方目标模拟脚本
│       └── sim_enemy.py               # 敌方目标发布器（支持预设 / 机动 / RViz 鼠标点选）
└── src/rm_sentry_nav/rm_behavior_tree/
    └── config/                        # 行为树 XML 文件所在目录
```

### 2. 环境与编译前置要求
- **双环境 DDS 互通**：`COD_loopback_sim`（Pixi / RoboStack Humble）与 `RM_PKA_Sentry`（系统 `/opt/ros/humble`）均固定使用 `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`（各一键脚本已自动设置）。
- **修改 XML 或 C++ 插件后必须重编**：行为树启动时读取的是 `install/share/rm_behavior_tree/config/<style>.xml`，改动 `rm_behavior_tree` 下的代码或 XML 后执行：
  ```bash
  cd ~/Sentry_2027/RM_PKA_Sentry
  source /opt/ros/humble/setup.bash
  colcon build --packages-select rm_behavior_tree
  ```

---

## 三、COD Loopback 仿真与导航栈启动（支持一键联启或分终端启动）

### 快捷方式：一键联合启动 COD 仿真 + PKA 导航(RViz2) + 左路追击测试版行为树
如需直接进行追击与战亡复活联调，可在 `RM_PKA_Sentry` 根目录一条命令拉起全部 3 个基础模块（自动隔离 Pixi 与系统 ROS 2 环境，按 `Ctrl+C` 或关闭 RViz2 自动清理全部进程）：
```bash
cd ~/Sentry_2027/RM_PKA_Sentry
bash run_loopback_pursuit.sh
```
- 常用参数：`--map rmuc_2025`、`--style RMUC_LEFT_PURSUIT_TEST`、`--no-rviz`、`--all-logs`、`--quiet`（三路完整日志均保存在 `log/loopback_pursuit/latest/`）。
- 启动后在 RViz2 点击 **`2D Pose Estimate`** 设初始位姿，再另开终端按需运行 `bash test/LEFT_PURSUIT/run_referee.sh` 与 `bash test/LEFT_PURSUIT/run_enemy.sh` 即可。

---

### 分终端启动方式（便于单独查看或重启某一模块）

### 终端 1：启动 COD Loopback 仿真与地图（Pixi 环境）
```bash
cd ~/Sentry_2027/COD_loopback_sim
pixi run sim-pka map:=rmuc_2025
```
- `map:=...` 支持传入地图名（如 `rmuc_2025`、`rmul_2025`）、`.yaml` 文件名或绝对路径。
- 该终端只负责启动 `map_server` 与 `loopback_simulator`，发布 `/map`、`/clock`、`/scan`、`/odom` 及 TF。

### 终端 2：启动 PKA 导航栈与 RViz2（系统 ROS 2 Humble）
```bash
cd ~/Sentry_2027/RM_PKA_Sentry
bash loopback_sim/run_pka_loopback_nav.sh
```
- **关键操作**：RViz2 窗口打开后，务必先点击顶部工具栏的 **`2D Pose Estimate`**，在地图自由区域点击并拖拽设定哨兵初始位姿。
- 只有下发初始位姿后，`loopback_simulator` 才会发布 `map -> odom` TF 和虚拟激光 `/scan`，Nav2 随后自动进入 `active` 状态。

---

## 四、行为树启动与 Groot2 监控（终端 3）

在 `RM_PKA_Sentry` 根目录下按需选择一套行为树启动：

| 测试套件 | 对应行为树 XML | 启动命令 | 说明 |
| :--- | :--- | :--- | :--- |
| **左路基础版** | `RMUC_LEFT.xml` | `bash test/LEFT/run_bt.sh` | 左路固定点 `(7.2, 4.7)`，前哨倒切 `(2.7, -0.6)`，低血/弹回 `(-1.5, -5.74)` |
| **右路基础版** | `RMUC_RIGHT.xml` | `bash test/RIGHT/run_bt.sh` | 右路固定点 `(5.15, -3.95)`，前哨倒切 `(2.7, -0.6)`，低血/弹回 `(-1.5, -5.74)` |
| **堡垒版** | `RMUC_FORTRESS.xml` | `bash test/FORTRESS/run_bt.sh` | 堡垒点 `(4.69, 0)`，低血/弹回 `(1.54, -4.47)`，不订阅 `outpost_hp` |
| **左路追击测试版** | `RMUC_LEFT_PURSUIT_TEST.xml` | `bash test/LEFT_PURSUIT/run_bt.sh` | 基于 `RMUC_LEFT` 新增**战亡挂起与 2027 自动复活 (`0x020D`↔`0x0120`)** + 拴绳多圈水波纹 LOS 追击 |

### Windows 宿主机 Groot2 实时监控
- 行为树节点默认在端口 `1667` 启动 `Groot2Publisher`。
- 在 Windows 打开 **Groot2** → 选择 **Monitor** → 地址填 `localhost`，端口填 `1667` → Connect 即可实时查看节点执行状态与黑板变量。

---

## 五、裁判系统模拟控制台使用方法（终端 4）

与终端 3 选用的行为树对应，启动对应的裁判系统模拟脚本（默认 5 Hz 持续发布，进入交互式控制台）：

```bash
cd ~/Sentry_2027/RM_PKA_Sentry
# 按所选行为树任选其一：
bash test/LEFT/run_referee.sh
# bash test/RIGHT/run_referee.sh
# bash test/FORTRESS/run_referee.sh
# bash test/LEFT_PURSUIT/run_referee.sh
```

### 1. 常用预设场景（控制台直接输入预设名回车）

#### `LEFT` / `LEFT_PURSUIT` / `RIGHT` 通用预设
| 预设名 | 含义与预期行为 |
| :--- | :--- |
| `pregame` | 未开赛（`game=0`）→ 回起点 `(0, 0)` |
| `attack` | **默认预设**：开赛满血满弹 + 前哨存活 → 前往左路 `(7.2, 4.7)` / 右路 `(5.15, -3.95)`，Run 姿态 |
| `battle` | 交战中中血（`hp=320, battling=1`）→ 保持当前进攻点，Defend 姿态 |
| `fortress_pose` | 刷到堡垒 RFID（`fortress=1`）→ 保持点位，Attack 姿态 |
| `outpost_down` | 前哨站被毁（`outpost=0`）→ 切换至中路点位 `(2.7, -0.6)`（追击版同步切换追击锚点） |
| `low_hp` | 低血量（`hp=150 <= 200`）→ **立即打断追击**并撤回补给区 `(-1.5, -5.74)` |
| `supplying` | 补给区回血中（`hp=320, supply=1`）→ 滞回留在补给区直到回满 `400` |
| `low_bullet` | 低弹量（`bullet=30 <= 50`）→ **立即打断追击**并撤回补给区 `(-1.5, -5.74)` |

#### `FORTRESS` 专属预设
- `pregame`、`fortress`（去堡垒 `(4.69, 0)` Run）、`fortress_attack`（刷卡 Attack）、`battle`（Defend）、`low_hp`（回 `(1.54, -4.47)`）、`supplying`、`low_bullet`。

#### `LEFT_PURSUIT` 专属战亡挂起与自动复活预设（RM 2027 `0x020D` ↔ `0x0120` 闭环）
`test/LEFT_PURSUIT/run_referee.sh` 额外发布 `sentry_info`（`0x020D`）并实时监听 `sentry_cmd`（`0x0120`）自动模拟裁判服务器复活结算：

| 预设名 / 快捷指令 | 场景内容与预期闭环行为 |
| :--- | :--- |
| `kill [秒数]` | 快捷指令（默认 `8s`）：立即令 `hp=0` 并启动复活读秒；行为树立刻取消 Nav2 目标并锁零速挂起，读秒完自动发 `bit0=1` 免费复活 |
| `dead_countdown` | 中期常规阵亡（`hp=0, remain=300s, outpost=1500, gold=300, cost=100`）→ 不乱花金币，原地挂起等 `8s` 读秒完自动免费复活 |
| `dead_free` | 阵亡且免费复活已就绪（`hp=0, can_free=1, can_instant=1`）→ 优先发 `bit0=1` 免费复活（不扣金币），复活后自动发清零同步帧 |
| `dead_instant_endgame` | 残局阵亡（`hp=0, remain=90s <= 120s, gold=300, cost=100`）→ 立即发 `bit1=1` 扣 `100` 金币买活重返战场 |
| `dead_instant_crisis` | 前哨已毁/基地受损阵亡（`hp=0, outpost=0, base=4500, gold=300`）→ 立即发 `bit1=1` 买活回防二阶段中路 |
| `dead_no_gold` | 残局阵亡但金币不足（`hp=0, cost=200 > gold=50`）→ 经济门控拦截买活，静默等 `8s` 读秒结束自动转免费复活 |

在 `PURSUIT_REF>` 控制台中还支持单项调节：`gold <金币>`、`cost <花费>`、`remain <剩余秒>`、`base <基地血量>`、`free <0|1>`、`instant <0|1>`、`revive_hp <恢复血量>`（如设 `revive_hp 150` 可验证半血复活后自动先去补给区回满血再出击）、`ack <0|1>`。

### 2. 单项字段修改与常用指令
在控制台提示符（如 `LEFT>`）下可直接修改任意单个字段：
```text
hp 180          # 修改当前血量 (0~400)
bullet 40       # 修改剩余发弹量
outpost 0       # 修改前哨站血量 (0=被毁, >0=存活)
supply 1        # 修改补给区 RFID 状态 (0/1)
fortress 1      # 修改堡垒 RFID 状态 (0/1)
battling 1      # 修改交战状态 (0/1)
game 4          # 修改比赛阶段 (4=比赛中, 0=未开始)
show            # 查看当前所有字段与预期行为
help            # 查看帮助
q               # 退出
```

### 3. 命令行参数（支持非交互/脚本化调用）
```bash
bash test/LEFT/run_referee.sh --preset pregame
bash test/LEFT/run_referee.sh --preset attack --hp 180 --rate 10 --no-interactive
```

---

## 六、敌方目标模拟与追击测试使用方法（终端 5，搭配 `LEFT_PURSUIT`）

使用 `RMUC_LEFT_PURSUIT_TEST.xml` 时，在终端 5 启动模拟敌车脚本：

```bash
cd ~/Sentry_2027/RM_PKA_Sentry
bash test/LEFT_PURSUIT/run_enemy.sh
```
该脚本默认以 10 Hz 向 `/tracker/target` 发布 `rm_interfaces/msg/Target`（`frame_id="map"`），同时向 `/sim_enemy/marker` 发布敌车圆柱、ID 标签与轨迹预览，并持续监听 RViz 的 `/clicked_point`。

### 1. 内置追击测试预设（`ENEMY>` 控制台直接输入名称回车）

| 预设名 | 场景内容 | 验证的算法能力 |
| :--- | :--- | :--- |
| `auto_demo` | **一键串行演示 6 阶段（约 49 s）** | 依次自动运行 `near_left → patrol_left → tether_pull → corner_los → flicker → clear` |
| `near_left` | 左路开阔近敌 `(5.0, 5.2)`, `id=3` | 正常触发追击，在理想交战距 `2.0 m` 附近选点并打断锚点导航 |
| `patrol_left` | 左路 4 航点 `0.8 m/s` 连续往返机动 | 动态目标 `>= 0.3 m` 无缝抢占（不刹停）+ `0.3 m` 死区防抖 |
| `tether_pull` | 远端拉扯 `(1.5, 5.5)`（距左锚 `5.76 m`） | 位于警戒圈（`6.0 m`）内但拉满拴绳，验证落点严格截断在 `move_radius = 3.5 m` 内 |
| `corner_los` | 障碍侧翼遇敌 `(10.5, 3.5)` | 验证多圈水波纹采样 + Bresenham LOS 通视检测，自动绕过墙柱寻找直视开火点 |
| `out_of_range` | 超距远敌 `(13.5, 1.0)`（距左锚 `7.3 m`） | 超出 `sense_radius = 6.0 m`，应忽略不追、坚守左路锚点 `(7.2, 4.7)` |
| `flicker` | 间歇丢帧敌车 `(5.2, 5.2)`（每 `1.0 s` 失锁 `0.4 s`） | 验证 `1.0 s` 视觉丢帧容忍：短暂丢目标不抽搐回锚 |
| `ignore_eng` | 豁免目标 `id=2` 在 `(5.5, 5.0)` | 验证 `ignore_ids="2;outpost;base"` 过滤生效，不追工程/建筑 |
| `near_center` | 中路近敌 `(4.8, -0.5)`, `id=4` | 配合裁判控制台输入 `outpost 0`，验证锚点切换至 `(2.7, -0.6)` 后在新区域追击 |
| `clear` | 清除目标（`tracking=false`） | 持续超过 `1.0 s` 丢帧容忍后取消追击目标，平滑返回驻守锚点 |

### 2. 自定义交互控制与 RViz 鼠标点选放敌
- **控制台手动命令**：
  ```text
  pos 6.0 5.0          # 放置静态敌车到 (6.0, 5.0)
  pos 5.5 5.0 2        # 放置静态敌车并指定 id="2"
  walk 9.5 3.4 0.8     # 让敌车以 0.8 m/s 平滑走到 (9.5, 3.4)
  id 3                 # 修改当前敌车 ID
  click teleport       # RViz 点击地图时敌车瞬移（默认）
  click walk           # RViz 点击地图时敌车平滑走过去
  show / help / q
  ```
- **RViz 鼠标实时操控**：
  1. 在 RViz 顶部工具栏点击 **`Publish Point`**；
  2. 直接在地图任意自由空间点一下，模拟敌车就会按 `click_mode` 瞬移或平滑移动到点击位置，哨兵会立即重新算点并追击。
- **启动命令行参数示例**：
  ```bash
  bash test/LEFT_PURSUIT/run_enemy.sh --preset auto_demo
  bash test/LEFT_PURSUIT/run_enemy.sh --preset near_left --click-mode walk --speed 1.0
  ```

### 3. RViz 追击可视化图例（`loopback_view.rviz` 已预配置）
- **白色方块**：当前驻守锚点（前哨存活 `(7.2, 4.7)` / 前哨被毁 `(2.7, -0.6)`）
- **青色圆环**：拴绳最大活动边界（`move_radius = 3.5 m`）
- **紫色圆环**：追击警戒范围（`sense_radius = 6.0 m`）
- **红色圆柱 + 文字标签**：模拟敌车当前位置、ID 与跟踪状态（`TRACK` / `DROP`）
- **蓝色圆环**：理想交战距离圈（`attack_radius = 2.0 m`）
- **绿 / 橙 / 灰小球**：候选采样点（绿=可行且通视，橙=可行但被遮挡，灰=不可行）
- **绿色箭头 + 连线**：最终选定的攻击位姿与通视线（绿线=直视通视，橙线=无直视降级绕行）

---

## 七、常见排查与附注

1. **Nav2 启动后不规划/不动**：检查是否已在 RViz 中点过 `2D Pose Estimate` 初始化位姿；确认终端 1 的 `sim-pka` 已正常发布 `/map` 与 `/scan`。
2. **修改 `config/*.xml` 后行为树未生效**：重新执行 `colcon build --packages-select rm_behavior_tree` 后重启终端 3。
3. **跨终端收不到 ROS 2 话题（WSL2 环境下）**：
   - 确认全部终端均使用 `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`；
   - 若宿主机开启了 TUN 模式 VPN 导致 FastRTPS 组播被虚拟网卡截流，可暂时关闭 TUN 模式，或通过 `FASTRTPS_DEFAULT_PROFILES_FILE` 将 `UDPv4` 白名单绑定到局域网/宿主网卡 IP。
4. **附：WSL2 独显渲染 Gazebo 启动备忘**（仅运行原版 Gazebo 仿真时使用）：
   ```bash
   cd ~/Sentry_2027/RM_PKA_Sentry
   MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA MESA_GL_VERSION_OVERRIDE=4.5 MESA_GLSL_VERSION_OVERRIDE=450 ./run_sim.sh
   ```
