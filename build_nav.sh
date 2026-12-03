#!/usr/bin/env bash
set -euo pipefail

# Start real-robot navigation after build_vision.sh has been run.
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ROS2_SETUP_FILE="${ROS2_SETUP_FILE:-/opt/ros/humble/setup.bash}"
WORLD="${NAV_WORLD:-lab2}"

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

if [[ ! -f "$SCRIPT_DIR/install/setup.bash" ]]; then
    echo "Workspace is not built: $SCRIPT_DIR/install/setup.bash" >&2
    echo "Run build_vision.sh first, then build the workspace if needed." >&2
    exit 1
fi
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

# 实车的云台/底盘 TF 由下位机经串口上报（rm_serial_driver 的 tf_broadcaster）。
# 注意：rm_sentry_reality_launch.py 本身【不启动】rm_serial_driver（该节点在 launch 里被注释掉了），
# 所以必须先跑自瞄套件（rm_bringup，内含 serial_driver），否则导航会一直等 TF。
if ! ros2 node list 2>/dev/null | grep -qE "serial_driver|serial_node"; then
    echo "⚠️  没有检测到串口节点（rm_serial_driver）。" >&2
    echo "    实车的云台/底盘 TF 由下位机经串口上报，缺失时 costmap 会一直等 base_link_fake → odom。" >&2
    echo "    请先在【另一个终端】启动自瞄套件：bash build_vision.sh" >&2
    echo "    （或单独 ros2 launch rm_bringup bringup.launch.py；其中包含 serial_driver）" >&2
fi

exec ros2 launch pb2025_nav_bringup rm_sentry_reality_launch.py \
    "world:=$WORLD" \
    "slam:=False" \
    "use_composition:=False" \
    "use_robot_state_pub:=True" \
    "use_respawn:=True" \
    "style:=${NAV_STYLE:-lab2}"