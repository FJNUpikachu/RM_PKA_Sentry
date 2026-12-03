#!/usr/bin/env bash
# 启动 Gazebo(Ignition) 仿真环境。世界由 rmu_gazebo_simulator/config/gz_world.yaml 决定（当前 rmuc_2025）。
# 先在另一个终端跑本脚本，等 Gazebo 界面出现后点左下角橙红色「启动」按钮，再跑 sim_nav.sh。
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

# spawn_robots.launch.py 需要 python 包 xmacro；系统未安装时用工作区 thirdparty 里的副本。
if ! python3 -c "import xmacro" >/dev/null 2>&1; then
    export PYTHONPATH="$SCRIPT_DIR/thirdparty/python${PYTHONPATH:+:$PYTHONPATH}"
fi

echo "[run_sim] 正在启动 Gazebo 仿真世界（世界由 config/gz_world.yaml 的 world 字段决定）..."
ros2 launch rmu_gazebo_simulator bringup_sim.launch.py &
LAUNCH_PID=$!

# Ignition Gazebo 启动后世界默认处于「暂停」状态，只有仿真步进时传感器才会采样，
# 所以必须先开始仿真（等价于点 GUI 左下角那个橙红色的「启动」按钮）。
# 这里等 /world/<name>/control 服务就绪后自动取消暂停（SDF 里世界名为 default）。
for _ in $(seq 1 40); do
    CONTROL_SVC="$(timeout 5 ign service -l 2>/dev/null | grep -m1 '^/world/[^/]*/control$' || true)"
    if [[ -n "$CONTROL_SVC" ]]; then
        if ign service -s "$CONTROL_SVC" \
                --reqtype ignition.msgs.WorldControl \
                --reptype ignition.msgs.Boolean \
                --timeout 3000 --req 'pause: false' >/dev/null 2>&1; then
            echo "[run_sim] 已自动开始仿真（等价于点 Gazebo 左下角橙红色「启动」按钮）"
        else
            echo "[run_sim] 自动开始仿真失败，请手动点 Gazebo 左下角橙红色「启动」按钮" >&2
        fi
        break
    fi
    sleep 1
done

wait "$LAUNCH_PID"
