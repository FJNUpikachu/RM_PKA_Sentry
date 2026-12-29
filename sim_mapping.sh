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
save_maps_before_shutdown() {
    # Ctrl+C reaches this wrapper before child launch processes are stopped.
    if [[ -z "$mapping_pid" ]]; then
        return 0
    fi

    printf '[sim_mapping] 正在保存 PCD 地图...\n'
    if timeout 20s ros2 service call "$namespace/small_point_lio/map_save" \
        std_srvs/srv/Trigger "{}"; then
        # small_point_lio writes the PCD asynchronously after the service response.
        for _ in {1..20}; do
            if [[ -s "$NAV_MAPPING_PCD_FILE" ]]; then
                printf '[sim_mapping] PCD 已保存: %s\n' "$NAV_MAPPING_PCD_FILE"
                break
            fi
            sleep 0.25
        done
    else
        printf '[sim_mapping] PCD 保存服务不可用，跳过 PCD 保存\n' >&2
    fi

    printf '[sim_mapping] 正在保存 2D 栅格地图...\n'
    if timeout 30s ros2 run nav2_map_server map_saver_cli \
        -t "$namespace/map" \
        -f "$output_dir/map" \
        --fmt pgm \
        --ros-args -p map_subscribe_transient_local:=true; then
        printf '[sim_mapping] 2D 地图已保存: %s/map.yaml 和 %s/map.pgm\n' "$output_dir" "$output_dir"
    else
        printf '[sim_mapping] 2D 地图保存失败，可能尚未生成 /map\n' >&2
    fi
}
cleanup() {
    trap - EXIT INT TERM
    save_maps_before_shutdown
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
# Run both launch trees in separate sessions so terminal Ctrl+C reaches this wrapper first.
setsid --wait bash run_sim.sh &
sim_pid=$!
setsid --wait bash sim_nav.sh &
mapping_pid=$!
wait -n "$sim_pid" "$mapping_pid"
