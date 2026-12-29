#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd -- "$SCRIPT_DIR/../.." && pwd)"
ROS2_SETUP_FILE="${ROS2_SETUP_FILE:-/opt/ros/humble/setup.bash}"
BT_STYLE="${BT_STYLE:-RMUL_2027}"

set +u
source "$ROS2_SETUP_FILE"
source "$WS_DIR/install/setup.bash"
set -u

export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"

exec ros2 launch rm_behavior_tree rm_behavior_tree.launch.py \
    "style:=$BT_STYLE" \
    use_sim_time:=True \
    "$@"
