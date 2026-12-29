#!/usr/bin/env bash
set -euo pipefail

# 在独立终端启动 RM_PKA_Sentry 2027 导航栈（ThetaStar + MINCO + HERO MPC），对接 COD_loopback_sim 的 pixi run sim-pka
# 不修改也不影响 RM_PKA_Sentry 原有的 Gazebo / 实车启动脚本与配置。
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd -- "$SCRIPT_DIR/.." && pwd)"
ROS2_SETUP_FILE="${ROS2_SETUP_FILE:-/opt/ros/humble/setup.bash}"

if [[ ! -f "$ROS2_SETUP_FILE" ]]; then
    echo "ROS 2 setup file not found: $ROS2_SETUP_FILE" >&2
    exit 1
fi

set +u
source "$ROS2_SETUP_FILE"
set -u

if [[ ! -f "$WS_DIR/install/setup.bash" ]]; then
    echo "Workspace is not built: $WS_DIR/install/setup.bash" >&2
    exit 1
fi

set +u
source "$WS_DIR/install/setup.bash"
set -u

# 避免海康 MVS SDK 旧版 libusb 遮蔽系统 libusb
SYSTEM_LIBUSB=/lib/x86_64-linux-gnu/libusb-1.0.so.0
[[ -e "$SYSTEM_LIBUSB" ]] || SYSTEM_LIBUSB=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0
if [[ -e "$SYSTEM_LIBUSB" && "${LD_LIBRARY_PATH:-}" == *"/opt/MVS/"* ]]; then
    export LD_PRELOAD="$SYSTEM_LIBUSB${LD_PRELOAD:+:$LD_PRELOAD}"
fi

# 确保 hero_mpc_controller 所需的 acados 运行时共享库可被加载（与 RPATH 双保险）
ACADOS_LIB_DIR="${ACADOS_INSTALL_DIR:-$WS_DIR/build/hero_deps/acados-install}/lib"
if [[ -d "$ACADOS_LIB_DIR" ]]; then
    export LD_LIBRARY_PATH="$ACADOS_LIB_DIR${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi

# 统一使用 FastRTPS 与 COD_loopback_sim (Pixi) 侧 DDS 互通
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"

exec ros2 launch "$SCRIPT_DIR/rm_sentry_loopback_nav_launch.py" "$@"
