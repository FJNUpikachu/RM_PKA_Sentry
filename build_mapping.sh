#!/usr/bin/env bash
set -euo pipefail

# Start real-robot mapping mode. Run build_vision.sh before this script.
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ROS2_SETUP_FILE="${ROS2_SETUP_FILE:-/opt/ros/humble/setup.bash}"
WORLD="${NAV_WORLD:-rmul_2026}"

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

# 建图（slam_launch）只需要 point_lio + pointcloud_to_laserscan + slam_toolbox，
# 不依赖云台 TF，所以【不需要】先启动自瞄套件。
# 但如果想用 cmd_vel 遥控机器人（而不是手推），串口节点（rm_serial_driver）仍需由
# 自瞄套件提供，此时可另开终端：bash build_vision.sh。
if ! ros2 node list 2>/dev/null | grep -qE "serial_driver|serial_node"; then
    echo "ℹ️  未检测到串口节点（rm_serial_driver）。" >&2
    echo "    建图本身不依赖串口；若只想用遥控器/手推移动机器人，可忽略此提示。" >&2
    echo "    若希望用 cmd_vel 控制底盘，请另开终端启动自瞄套件：bash build_vision.sh" >&2
fi

exec ros2 launch pb2025_nav_bringup rm_sentry_reality_launch.py \
    "world:=$WORLD" \
    "mapping:=True" \
    "slam:=True" \
    "use_composition:=False" \
    "use_robot_state_pub:=True" \
    "use_respawn:=True" \
    "style:=${NAV_STYLE:-RMUL33333}"