#!/usr/bin/env bash
set -eo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ros_setup="${ROS2_SETUP_FILE:-/opt/ros/humble/setup.bash}"
if [[ ! -f "$ros_setup" ]]; then
    printf '[sim_teleop] 找不到 ROS 环境文件 %s\n' "$ros_setup" >&2
    exit 1
fi

source "$ros_setup"
exec python3 "$script_dir/scripts/sim_teleop.py" --global "$@"
