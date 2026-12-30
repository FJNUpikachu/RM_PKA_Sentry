#!/usr/bin/env bash
# 一键联合启动：
#   1. COD Loopback 仿真端（Pixi / RoboStack Humble: map_server + loopback_simulator）
#   2. RM_PKA_Sentry 2027 导航栈与 RViz2（系统 ROS 2 Humble: ThetaStar + MINCO + HERO MPC）
#   3. 2027 行为树（默认 RMUC_2027 前哨存活固定锚点/前哨倒切自由追击；加 --rmul 切为 RMUL_2027 联盟赛模式）
#
# 保持双环境完全解耦（不修改 PKA 原有 Gazebo / 实车导航配置）；
# 按 Ctrl+C 或关闭 RViz2 窗口会自动回收全部 3 个进程组，不留僵尸进程。

set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
COD_DIR="${COD_LOOPBACK_DIR:-$SCRIPT_DIR/../COD_loopback_sim}"
MAP_NAME="${LOOPBACK_MAP:-rmuc_2027_01}"
BT_STYLE="${BT_STYLE:-RMUC_2027}"
SIM_PROFILE="RMUC_2027"
USE_RVIZ="True"
COD_WAIT_MAX="${COD_WAIT_MAX:-25}"
NAV_DELAY_SEC="${NAV_DELAY_SEC:-3}"
LOG_MODE="bt"  # bt | all | quiet

usage() {
    cat <<EOF
用法: bash $(basename "$0") [选项]

一键启动 COD Loopback 仿真 + PKA 导航栈(RViz2) + 2027 行为树。

选项:
  --rmuc                 启用 RMUC 2027 超级对抗赛模式 (map:=rmuc_2027_01, style:=RMUC_2027，默认；含双方堡垒，前哨存活左路拴绳 / 前哨倒切自由追击)
  --rmul                 启用 RMUL 2027 联盟赛模式 (map:=rmul_2027, style:=RMUL_2027，中心绿框巡逻 + 无补弹 + 低血/复活/虚弱回补 + x<=7.75 围栏追击)
  --map <地图名/路径>    指定 COD 仿真地图 (默认: rmuc_2027_01；无堡垒版可用 rmuc_2027)
  --style <XML文件名>    指定行为树样式 (默认: RMUC_2027)
  --cod-dir <目录>       指定 COD_loopback_sim 路径 (默认: ../COD_loopback_sim)
  --no-rviz              无头模式，不启动 RViz2 (use_rviz:=False)
  --nav-delay <秒>       PKA 导航启动后等待多久再拉起行为树 (默认: 3)
  --all-logs             在当前终端同时滚动显示 COD / NAV / BT 三路日志
  --quiet                不在当前终端滚动日志（仅写入 log/loopback_pursuit/latest/）
  -h, --help             显示此帮助信息

环境变量:
  COD_LOOPBACK_DIR       覆盖 COD_loopback_sim 目录
  RMW_IMPLEMENTATION     DDS 实现 (默认: rmw_fastrtps_cpp)
  FASTRTPS_DEFAULT_PROFILES_FILE  可选 FastRTPS 网卡/SHM 配置文件路径
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --rmuc|--left|--tethered|--free)
            MAP_NAME="rmuc_2027_01"
            BT_STYLE="RMUC_2027"
            SIM_PROFILE="RMUC_2027"
            shift
            ;;
        --rmul)
            MAP_NAME="rmul_2027"
            BT_STYLE="RMUL_2027"
            SIM_PROFILE="RMUL_2027"
            shift
            ;;
        --map)
            MAP_NAME="$2"
            shift 2
            ;;
        --style)
            BT_STYLE="$2"
            if [[ "$BT_STYLE" == RMUL* ]]; then
                SIM_PROFILE="RMUL_2027"
            else
                SIM_PROFILE="RMUC_2027"
            fi
            shift 2
            ;;
        --cod-dir)
            COD_DIR="$2"
            shift 2
            ;;
        --no-rviz)
            USE_RVIZ="False"
            shift
            ;;
        --nav-delay)
            NAV_DELAY_SEC="$2"
            shift 2
            ;;
        --all-logs)
            LOG_MODE="all"
            shift
            ;;
        --quiet)
            LOG_MODE="quiet"
            shift
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "[错误] 未知参数: $1 (使用 --help 查看用法)" >&2
            exit 1
            ;;
    esac
done

# ── 前置环境与路径检查 ────────────────────────────────────────────────────────
PIXI_BIN="$(command -v pixi || true)"
if [[ -z "$PIXI_BIN" && -x "$HOME/.pixi/bin/pixi" ]]; then
    PIXI_BIN="$HOME/.pixi/bin/pixi"
fi
if [[ -z "$PIXI_BIN" ]]; then
    echo "[错误] 未找到 pixi 可执行文件，请确认已安装 Pixi 并加入 PATH（或位于 ~/.pixi/bin/pixi）。" >&2
    exit 1
fi

COD_DIR="$(cd -- "$COD_DIR" 2>/dev/null && pwd || true)"
if [[ -z "$COD_DIR" || ! -f "$COD_DIR/pixi.toml" ]]; then
    echo "[错误] 未找到有效的 COD_loopback_sim 目录（需包含 pixi.toml），可通过 --cod-dir 或 COD_LOOPBACK_DIR 指定。" >&2
    exit 1
fi

NAV_SCRIPT="$SCRIPT_DIR/loopback_sim/run_pka_loopback_nav.sh"
BT_SIM_DIR="$SCRIPT_DIR/loopback_BT_sim/$SIM_PROFILE"
BT_SCRIPT="$BT_SIM_DIR/run_bt.sh"
[[ -f "$NAV_SCRIPT" ]] || { echo "[错误] 缺少脚本: $NAV_SCRIPT" >&2; exit 1; }
[[ -f "$BT_SCRIPT" ]]  || { echo "[错误] 缺少脚本: $BT_SCRIPT" >&2; exit 1; }
[[ -f "$SCRIPT_DIR/install/setup.bash" ]] || {
    echo "[错误] PKA 工作区尚未编译: $SCRIPT_DIR/install/setup.bash" >&2
    exit 1
}

export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"

# 若检测到 WSL2 TUN VPN 虚拟网卡默认路由且未指定 FastRTPS 配置，给出温和提示
if [[ -z "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" ]] && command -v ip >/dev/null 2>&1; then
    if ip route 2>/dev/null | grep -qE '^default via 198\.18\.'; then
        echo "[提示] 检测到默认路由指向 TUN 虚拟网卡 (198.18.x.x)，若跨终端收不到话题请关闭宿主机 VPN TUN 模式或设置 FASTRTPS_DEFAULT_PROFILES_FILE。"
    fi
fi

# ── 日志目录准备 ──────────────────────────────────────────────────────────────
RUN_TS="$(date +%Y-%m-%d_%H%M%S)"
LOG_ROOT="$SCRIPT_DIR/log/loopback_pursuit"
LOG_DIR="$LOG_ROOT/$RUN_TS"
mkdir -p "$LOG_DIR"
ln -sfn "$LOG_DIR" "$LOG_ROOT/latest"

COD_LOG="$LOG_DIR/cod_sim.log"
NAV_LOG="$LOG_DIR/pka_nav.log"
BT_LOG="$LOG_DIR/bt_pursuit.log"
touch "$COD_LOG" "$NAV_LOG" "$BT_LOG"

COD_PID=""
NAV_PID=""
BT_PID=""
TAIL_PID=""
CLEANED_UP=0

kill_pgroup() {
    local sig="$1"
    local pid="$2"
    [[ -n "$pid" ]] || return 0
    if kill -0 "$pid" 2>/dev/null; then
        kill "-$sig" -- "-$pid" 2>/dev/null || kill "-$sig" "$pid" 2>/dev/null || true
    fi
}

pgroup_alive() {
    local pid="$1"
    [[ -n "$pid" ]] || return 1
    kill -0 -- "-$pid" 2>/dev/null || kill -0 "$pid" 2>/dev/null
}

cleanup() {
    if [[ "$CLEANED_UP" -eq 1 ]]; then
        return 0
    fi
    CLEANED_UP=1

    echo ""
    echo "[launcher] 正在停止全部仿真、导航与行为树进程..."

    if [[ -n "$TAIL_PID" ]] && kill -0 "$TAIL_PID" 2>/dev/null; then
        kill "$TAIL_PID" 2>/dev/null || true
    fi

    # 逆序优雅关闭：行为树 -> PKA 导航/RViz -> COD Loopback 仿真
    for pid in "$BT_PID" "$NAV_PID" "$COD_PID"; do
        kill_pgroup INT "$pid"
    done

    local i
    for i in $(seq 1 40); do
        if ! pgroup_alive "$BT_PID" && ! pgroup_alive "$NAV_PID" && ! pgroup_alive "$COD_PID"; then
            break
        fi
        sleep 0.1
    done

    for pid in "$BT_PID" "$NAV_PID" "$COD_PID"; do
        if pgroup_alive "$pid"; then
            kill_pgroup TERM "$pid"
        fi
    done
    sleep 0.5
    for pid in "$BT_PID" "$NAV_PID" "$COD_PID"; do
        if pgroup_alive "$pid"; then
            kill_pgroup KILL "$pid"
        fi
    done

    wait 2>/dev/null || true
    echo "[launcher] 全部进程已退出。本次日志目录: $LOG_DIR"
}

trap cleanup INT TERM EXIT

# ── 1. 启动 COD Loopback 仿真（隔离清理宿主机 ROS2 变量，防污染 Pixi Python 3.11）──
echo "[1/3] 启动 COD Loopback 仿真 (map:=$MAP_NAME)..."
setsid bash -c '
    unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH \
          ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION ROS_PACKAGE_PATH \
          PYTHONPATH LD_LIBRARY_PATH LD_PRELOAD
    cd "$1"
    exec "$2" run sim-pka "map:=$3"
' _ "$COD_DIR" "$PIXI_BIN" "$MAP_NAME" >"$COD_LOG" 2>&1 &
COD_PID=$!

# 等待 COD Loopback 仿真完成启动（最多 COD_WAIT_MAX 秒）
echo -n "[1/3] 等待 COD 仿真就绪"
COD_READY=0
for _ in $(seq 1 $((COD_WAIT_MAX * 2))); do
    if ! kill -0 "$COD_PID" 2>/dev/null; then
        echo ""
        echo "[错误] COD Loopback 仿真启动失败提前退出，最后 30 行日志:" >&2
        tail -n 30 "$COD_LOG" >&2 || true
        exit 1
    fi
    if grep -qE "loopback_simulator|Activating map_server|Creating bond|Managed nodes are active" "$COD_LOG" 2>/dev/null; then
        COD_READY=1
        break
    fi
    echo -n "."
    sleep 0.5
done
echo ""
if [[ "$COD_READY" -eq 1 ]]; then
    echo "[1/3] COD Loopback 仿真已就绪 (PID=$COD_PID)"
else
    echo "[1/3] COD 仿真仍在初始化中 (PID=$COD_PID)，继续拉起后续模块..."
fi

# ── 2. 启动 PKA 导航栈与 RViz2 ───────────────────────────────────────────────
echo "[2/3] 启动 PKA 导航栈 (use_rviz:=$USE_RVIZ)..."
setsid bash "$NAV_SCRIPT" "use_rviz:=$USE_RVIZ" >"$NAV_LOG" 2>&1 &
NAV_PID=$!

for _ in $(seq 1 $((NAV_DELAY_SEC * 2))); do
    if ! kill -0 "$COD_PID" 2>/dev/null; then
        echo "[错误] COD 仿真异常退出，见日志: $COD_LOG" >&2
        tail -n 20 "$COD_LOG" >&2 || true
        exit 1
    fi
    if ! kill -0 "$NAV_PID" 2>/dev/null; then
        echo "[错误] PKA 导航栈启动失败提前退出，最后 30 行日志:" >&2
        tail -n 30 "$NAV_LOG" >&2 || true
        exit 1
    fi
    sleep 0.5
done
echo "[2/3] PKA 导航栈已启动 (PID=$NAV_PID)"

# ── 3. 启动左路追击测试版行为树 ──────────────────────────────────────────────
echo "[3/3] 启动行为树 (style:=$BT_STYLE)..."
setsid bash "$BT_SCRIPT" "style:=$BT_STYLE" >"$BT_LOG" 2>&1 &
BT_PID=$!
sleep 0.5
if ! kill -0 "$BT_PID" 2>/dev/null; then
    echo "[错误] 行为树启动失败提前退出，最后 30 行日志:" >&2
    tail -n 30 "$BT_LOG" >&2 || true
    exit 1
fi
echo "[3/3] 行为树已启动 (PID=$BT_PID)"

# ── 打印联调指引 ──────────────────────────────────────────────────────────────
cat <<EOF

========================================================================
 一键联调环境已全部拉起（RMW=$RMW_IMPLEMENTATION）
  - COD Loopback 仿真 : PID=$COD_PID  日志: $COD_LOG
  - PKA 导航 + RViz2  : PID=$NAV_PID  日志: $NAV_LOG
  - 行为树 ($BT_STYLE): PID=$BT_PID  日志: $BT_LOG
  - 最新日志快捷目录  : $LOG_ROOT/latest

 操作步骤:
  1. 在 RViz2 顶部点击 [2D Pose Estimate] 在地图空旷处设定哨兵初始位姿
  2. 新开终端启动裁判系统模拟（含 2027 战亡自动复活闭环）:
       cd "$SCRIPT_DIR" && bash loopback_BT_sim/$SIM_PROFILE/run_referee.sh
  3. 新开终端启动敌方目标模拟（支持 auto_demo / 预设 / RViz Publish Point）:
       cd "$SCRIPT_DIR" && bash loopback_BT_sim/$SIM_PROFILE/run_enemy.sh
  4. Windows 宿主机 Groot2 Monitor 连接: localhost:1667

 退出方式: 按 Ctrl+C 或直接关闭 RViz2 窗口，全部 3 个模块将自动清理退出。
========================================================================
EOF

# ── 按需在前台滚动日志 ────────────────────────────────────────────────────────
if [[ "$LOG_MODE" == "bt" ]]; then
    tail -n +1 -f "$BT_LOG" &
    TAIL_PID=$!
elif [[ "$LOG_MODE" == "all" ]]; then
    tail -n +1 -f "$COD_LOG" "$NAV_LOG" "$BT_LOG" &
    TAIL_PID=$!
fi

# ── 进程看护循环：任一核心模块退出即联动回收全部模块 ──────────────────────────
while true; do
    if ! kill -0 "$COD_PID" 2>/dev/null; then
        echo "[launcher] COD Loopback 仿真已退出，触发联动退出。"
        break
    fi
    if ! kill -0 "$NAV_PID" 2>/dev/null; then
        echo "[launcher] PKA 导航栈 / RViz2 已退出，触发联动退出。"
        break
    fi
    if ! kill -0 "$BT_PID" 2>/dev/null; then
        echo "[launcher] 行为树节点已退出，触发联动退出。"
        break
    fi
    sleep 0.5
done
