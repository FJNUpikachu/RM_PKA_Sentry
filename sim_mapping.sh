#!/usr/bin/env bash
set -euo pipefail
set -m

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export NAV_NAMESPACE="${NAV_NAMESPACE:-red_standard_robot1}"
export NAV_MAPPING=true
export NAV_RELOCALIZATION=false

mkdir -p "$SCRIPT_DIR/log/sim_mapping"
output_dir="$(mktemp -d "$SCRIPT_DIR/log/sim_mapping/$(date +%Y%m%d-%H%M%S)-XXXXXX")"
export NAV_MAPPING_PCD_FILE="$output_dir/map.pcd"
namespace="/${NAV_NAMESPACE#/}"
namespace="${namespace%/}"

printf '[sim_mapping] PCD: %s\n' "$NAV_MAPPING_PCD_FILE"
printf '[sim_mapping] 保存 2D 地图（另开已 source ROS 和工作区的终端）:\n'
printf 'ros2 run nav2_map_server map_saver_cli -t %q -f %q --fmt pgm --ros-args -p map_subscribe_transient_local:=true\n' \
    "$namespace/map" "$output_dir/map"
printf 'ros2 service call %q std_srvs/srv/Trigger {}\n' "$namespace/small_point_lio/map_save"

sim_pid=
mapping_pid=
cleanup() {
    if [[ -n "$mapping_pid" ]]; then
        kill -INT -- "-$mapping_pid" 2>/dev/null || true
    fi
    if [[ -n "$sim_pid" ]]; then
        kill -INT -- "-$sim_pid" 2>/dev/null || true
    fi
    wait
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

cd "$SCRIPT_DIR"
bash run_sim.sh &
sim_pid=$!
bash sim_nav.sh &
mapping_pid=$!
wait -n "$sim_pid" "$mapping_pid"
