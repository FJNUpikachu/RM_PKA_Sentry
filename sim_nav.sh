#!/usr/bin/env bash
set -euo pipefail

# Start navigation or mapping for a single simulated robot after run_sim.sh.
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ROS2_SETUP_FILE="${ROS2_SETUP_FILE:-/opt/ros/humble/setup.bash}"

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
# 符号），它会遮蔽系统 libusb，导致 PCL 的 libpcl_io 在运行时加载失败：small_point_lio 以
# symbol lookup error 退出（exit code 127），small_gicp_relocalization 组件 dlopen 失败。
# 这里强制预加载系统 libusb：SONAME/ABI 相同，MVS 的其他库解析不受影响。
SYSTEM_LIBUSB=/lib/x86_64-linux-gnu/libusb-1.0.so.0
[[ -e "$SYSTEM_LIBUSB" ]] || SYSTEM_LIBUSB=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0
if [[ -e "$SYSTEM_LIBUSB" && "${LD_LIBRARY_PATH:-}" == *"/opt/MVS/"* ]]; then
    export LD_PRELOAD="$SYSTEM_LIBUSB${LD_PRELOAD:+:$LD_PRELOAD}"
fi

command -v ros2 >/dev/null 2>&1 || { echo "ros2 command is unavailable." >&2; exit 1; }

SIM_SHARE="$(ros2 pkg prefix --share sentry_gazebo)"
WORLD="${NAV_WORLD:-$(python3 -c 'import sys, yaml; print(yaml.safe_load(open(sys.argv[1]))["active_map"])' "$SIM_SHARE/resource/config/gazebo_maps.yaml")}"
NAV_SHARE="$(ros2 pkg prefix --share pb2025_nav_bringup)"
SIM_PROFILE="${NAV_SIM_PROFILE:-sentry}"
case "${SIM_PROFILE,,}" in
    sentry)
        PARAMS_FILE="${NAV_PARAMS_FILE:-$NAV_SHARE/config/simulation/nav2_params_sentry.yaml}"
        WAIT_TOPICS=$'/clock rosgraph_msgs/msg/Clock clock\n/livox/imu sensor_msgs/msg/Imu header\n/livox/lidar sensor_msgs/msg/PointCloud2 header'
        ;;
    mecanum)
        PARAMS_FILE="${NAV_PARAMS_FILE:-$NAV_SHARE/config/simulation/nav2_params.yaml}"
        WAIT_TOPICS=$'/clock rosgraph_msgs/msg/Clock clock\n/mbot/imu/data sensor_msgs/msg/Imu header\n/mbot/velodyne_points sensor_msgs/msg/PointCloud2 header'
        ;;
    *)
        echo "[sim_nav] 未知 NAV_SIM_PROFILE=$SIM_PROFILE，仅支持 sentry 或 mecanum。" >&2
        exit 1
        ;;
esac
MAPPING="${NAV_MAPPING:-false}"
RELOCALIZATION="${NAV_RELOCALIZATION:-false}"
mapping_args=()
case "${MAPPING,,}" in
    true|1)
        if [[ "${RELOCALIZATION,,}" == "true" || "$RELOCALIZATION" == "1" ]]; then
            echo "[sim_nav] 建图与重定位互斥，请设置 NAV_RELOCALIZATION=false。" >&2
            exit 1
        fi
        mapping_args+=("mapping_pcd_file:=${NAV_MAPPING_PCD_FILE:-$SCRIPT_DIR/sim_map.pcd}")
        echo "[sim_nav] 正在启动 $WORLD 的仿真建图 (profile=$SIM_PROFILE)"
        ;;
    false|0)
        if [[ ! -f "$NAV_SHARE/map/simulation/$WORLD.yaml" || ! -f "$NAV_SHARE/map/simulation/$WORLD.pgm" ]]; then
            echo "[sim_nav] 找不到 $WORLD 的导航栅格地图，请先用 sim_mapping.sh 建图或指定已有地图的 NAV_WORLD。" >&2
            exit 1
        fi
        echo "[sim_nav] 正在加载 $WORLD 的导航地图 (profile=$SIM_PROFILE)"
        ;;
    *)
        echo "[sim_nav] NAV_MAPPING 需为 true、false、1 或 0。" >&2
        exit 1
        ;;
esac

# Wait until Gazebo has spawned the robot and started publishing sensor data.
while read -r topic type field; do
    [[ -z "$topic" ]] && continue
    if ! timeout 60 ros2 topic echo --once --qos-profile sensor_data "$topic" "$type" --field "$field" </dev/null >/dev/null 2>&1; then
        echo "[sim_nav] 未收到 $topic，已停止启动导航。请确认 run_sim.sh 仍在运行且 Gazebo 正在步进。" >&2
        exit 1
    fi
done <<< "$WAIT_TOPICS"

exec ros2 launch pb2025_nav_bringup rm_sentry_simulation_launch.py \
    "world:=$WORLD" "namespace:=${NAV_NAMESPACE:-red_standard_robot1}" \
    "params_file:=$PARAMS_FILE" \
    "use_rviz:=${NAV_USE_RVIZ:-true}" "relocalization:=$RELOCALIZATION" \
    "mapping:=$MAPPING" "use_composition:=${NAV_USE_COMPOSITION:-false}" \
    "${mapping_args[@]}"
