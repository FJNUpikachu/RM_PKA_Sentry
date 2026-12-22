#!/usr/bin/env bash
set -euo pipefail

# Start the single-robot simulation mode. Run build_vision.sh before this script.
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ROS2_SETUP_FILE="${ROS2_SETUP_FILE:-/opt/ros/humble/setup.bash}"
WORLD="${NAV_WORLD:-rmuc_2025}"

if [[ ! -f "$ROS2_SETUP_FILE" ]]; then
    echo "ROS 2 setup file not found: $ROS2_SETUP_FILE" >&2
    exit 1
fi
# ROS 2's setup scripts read variables that may be unset (e.g.
# AMENT_TRACE_SETUP_FILES), which conflicts with `set -u`. Disable nounset
# around sourcing and restore it afterwards.
set +u
source "$ROS2_SETUP_FILE"
set -u
[[ -f "$SCRIPT_DIR/install/setup.bash" ]] || { echo "Workspace is not built: $SCRIPT_DIR/install/setup.bash" >&2; exit 1; }
set +u
source "$SCRIPT_DIR/install/setup.bash"
set -u

# 海康 MVS SDK 在 LD_LIBRARY_PATH 里带了一份旧版 libusb-1.0.so.0（缺 libusb_set_option
# 符号），它会遮蔽系统 libusb，导致 PCL 的 libpcl_io 在运行时加载失败：point_lio 以
# symbol lookup error 退出（exit code 127），small_gicp_relocalization 组件 dlopen 失败。
# 这里强制预加载系统 libusb：SONAME/ABI 相同，MVS 的其他库解析不受影响。
SYSTEM_LIBUSB=/lib/x86_64-linux-gnu/libusb-1.0.so.0
[[ -e "$SYSTEM_LIBUSB" ]] || SYSTEM_LIBUSB=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0
if [[ -e "$SYSTEM_LIBUSB" && "${LD_LIBRARY_PATH:-}" == *"/opt/MVS/"* ]]; then
    export LD_PRELOAD="$SYSTEM_LIBUSB${LD_PRELOAD:+:$LD_PRELOAD}"
fi

command -v ros2 >/dev/null 2>&1 || { echo "ros2 command is unavailable." >&2; exit 1; }

# 导航栈只起导航/定位/rviz，它需要一个已经在跑的 Gazebo 仿真世界提供点云、IMU 和 odom。
# 世界没起来时所有节点都会卡在等 TF（gimbal_yaw_fake / odom 都不存在），这里提前提醒。
if ! timeout 5 ign service -l 2>/dev/null | grep -q "^/world/"; then
    echo "⚠️  没有检测到运行中的 Gazebo 仿真世界。" >&2
    echo "    请先在【另一个终端】执行:  bash run_sim.sh" >&2
    echo "    等它打印 [run_sim] 已自动开始仿真 之后，再运行本脚本。" >&2
    echo "    （若仿真确实已在运行，可以忽略这条提示。）" >&2
fi

exec ros2 launch pb2025_nav_bringup rm_sentry_simulation_launch.py \
    "world:=$WORLD" \
    "mapping:=${NAV_MAPPING:-${NAV_SLAM:-False}}" \
    "slam:=${NAV_SLAM:-False}"