#!/usr/bin/env bash
# 仿真侧（Gazebo）诊断脚本。
# 用法：在 `bash run_sim.sh` 跑着的时候，另开终端执行：
#     bash diag_sim.sh
# 然后把输出整段贴出来。
set -u

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ROS2_SETUP_FILE="${ROS2_SETUP_FILE:-/opt/ros/humble/setup.bash}"

set +u
source "$ROS2_SETUP_FILE"
if [[ -f "$SCRIPT_DIR/install/setup.bash" ]]; then
    source "$SCRIPT_DIR/install/setup.bash"
fi
set -u

echo "Gazebo Classic 仿真状态"
if timeout 5 ros2 service list | grep -Fxq /spawn_entity; then
    echo "已发现 /spawn_entity"
else
    echo "尚未发现 /spawn_entity"
fi
for topic in /clock /mbot/imu/data /mbot/velodyne_points /mbot/odom; do
    printf '%s ' "$topic"
    if timeout 8 ros2 topic echo --once --qos-profile sensor_data "$topic" >/dev/null 2>&1; then
        echo "有数据"
    else
        echo "未收到数据"
    fi
done
