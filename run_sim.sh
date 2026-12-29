#!/usr/bin/env bash
# 启动 Gazebo Classic，可用 NAV_WORLD 覆盖 gazebo_maps.yaml 的 active_map。
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ROS2_SETUP_FILE="${ROS2_SETUP_FILE:-/opt/ros/humble/setup.bash}"

if [[ ! -f "$ROS2_SETUP_FILE" ]]; then
    echo "ROS 2 setup file not found: $ROS2_SETUP_FILE" >&2
    exit 1
fi
set +u
source "$ROS2_SETUP_FILE"
set -u
[[ -f "$SCRIPT_DIR/install/setup.bash" ]] || { echo "Workspace is not built: $SCRIPT_DIR/install/setup.bash" >&2; exit 1; }
set +u
source "$SCRIPT_DIR/install/setup.bash"
set -u

# 海康 MVS SDK 自带的旧 libusb 会遮蔽系统 libusb，导致 PCL 的 libpcl_io 加载失败。
SYSTEM_LIBUSB=/lib/x86_64-linux-gnu/libusb-1.0.so.0
[[ -e "$SYSTEM_LIBUSB" ]] || SYSTEM_LIBUSB=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0
if [[ -e "$SYSTEM_LIBUSB" && "${LD_LIBRARY_PATH:-}" == *"/opt/MVS/"* ]]; then
    export LD_PRELOAD="$SYSTEM_LIBUSB${LD_PRELOAD:+:$LD_PRELOAD}"
fi

cleanup_stale_workspace_gazebo() {
    local proc_dir
    local pid
    local executable
    local process_cwd
    local -a stale_pids=()

    for proc_dir in /proc/[0-9]*; do
        pid="${proc_dir##*/}"
        executable="$(readlink -f "$proc_dir/exe" 2>/dev/null || true)"
        process_cwd="$(readlink -f "$proc_dir/cwd" 2>/dev/null || true)"

        case "${executable##*/}" in
            gzserver|gzserver-*|gzclient|gzclient-*)
                ;;
            *)
                continue
                ;;
        esac

        if [[ "$process_cwd" == "$SCRIPT_DIR" || "$process_cwd" == "$SCRIPT_DIR/"* ]]; then
            stale_pids+=("$pid")
        fi
    done

    if ((${#stale_pids[@]} == 0)); then
        return
    fi

    echo "[run_sim] 清理当前工作区残留的 Gazebo 进程: ${stale_pids[*]}"
    kill -TERM "${stale_pids[@]}" 2>/dev/null || true

    for _ in {1..15}; do
        local running_pids=()
        for pid in "${stale_pids[@]}"; do
            if kill -0 "$pid" 2>/dev/null; then
                running_pids+=("$pid")
            fi
        done
        if ((${#running_pids[@]} == 0)); then
            return
        fi
        sleep 0.2
    done

    echo "[run_sim] 强制结束未退出的 Gazebo 进程: ${running_pids[*]}" >&2
    kill -KILL "${running_pids[@]}" 2>/dev/null || true
}

cleanup_stale_workspace_gazebo

export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-${WSL_DISTRO_NAME:+1}}"
SIM_SHARE="$(ros2 pkg prefix --share sentry_gazebo)"
MAP_CONFIG="$SIM_SHARE/resource/config/gazebo_maps.yaml"
WORLD="${NAV_WORLD:-$(python3 -c 'import sys, yaml; print(yaml.safe_load(open(sys.argv[1]))["active_map"])' "$MAP_CONFIG")}"
SIM_PROFILE="${NAV_SIM_PROFILE:-sentry}"
echo "[run_sim] Gazebo Classic 模式=$SIM_PROFILE 地图=$WORLD"
exec ros2 launch sentry_gazebo sentry_classic_gazebo.launch.py \
    "sim_profile:=$SIM_PROFILE" "map_name:=$WORLD" \
    "gui:=${NAV_SIM_GUI:-true}" "nav_namespace:=${NAV_NAMESPACE:-red_standard_robot1}"
