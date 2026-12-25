#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd -- "$SCRIPT_DIR/../.." && pwd)"
ROS2_SETUP_FILE="${ROS2_SETUP_FILE:-/opt/ros/humble/setup.bash}"
BT_STYLE="${BT_STYLE:-RMUC_LEFT_PURSUIT_TEST}"

FORWARD_ARGS=()
for arg in "$@"; do
    case "$arg" in
        --free)
            BT_STYLE="RMUC_FREE_PURSUIT_TEST"
            ;;
        --left|--tethered)
            BT_STYLE="RMUC_LEFT_PURSUIT_TEST"
            ;;
        *)
            FORWARD_ARGS+=("$arg")
            ;;
    esac
done

set +u
source "$ROS2_SETUP_FILE"
source "$WS_DIR/install/setup.bash"
set -u

export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"

exec ros2 launch rm_behavior_tree rm_behavior_tree.launch.py \
    "style:=$BT_STYLE" \
    use_sim_time:=True \
    "${FORWARD_ARGS[@]}"
