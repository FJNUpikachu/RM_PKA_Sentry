#!/usr/bin/env bash
# 仿真/导航数据流诊断脚本。
# 用法：在两个终端分别跑着 `bash run_sim.sh` 和 `bash sim_nav.sh` 时，再开第三个终端执行：
#     bash diag_nav.sh
# 然后把输出整段贴出来即可。
set -u

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ROS2_SETUP_FILE="${ROS2_SETUP_FILE:-/opt/ros/humble/setup.bash}"
NS="/red_standard_robot1"

set +u
source "$ROS2_SETUP_FILE"
if [[ -f "$SCRIPT_DIR/install/setup.bash" ]]; then
    source "$SCRIPT_DIR/install/setup.bash"
fi
set -u

echo "############ 1. 运行中的节点 ############"
ros2 node list 2>/dev/null | sort

echo
echo "############ 2. 关键话题是否有数据（每个最多 5 秒）############"
topics=(
  "/clock"
  "$NS/livox/lidar"
  "$NS/livox/imu"
  "$NS/velodyne_points"
  "$NS/aft_mapped_to_init"
  "$NS/cloud_registered"
  "$NS/lidar_odometry"
  "$NS/odometry"
  "$NS/chassis_odometry_gt"
)
for t in "${topics[@]}"; do
    printf "%-58s " "$t"
    line=$(timeout 6 ros2 topic hz "$t" 2>/dev/null | grep "average rate" | head -1)
    if [[ -z "$line" ]]; then
        echo "【无数据】"
    else
        echo "$line"
    fi
done

echo
echo "############ 3. point_lio 实际生效的参数 ############"
for p in "common.lid_topic" "common.imu_topic" "preprocess.lidar_type" "preprocess.scan_line" "publish.tf_send_en"; do
    printf "%-32s " "$p"
    timeout 5 ros2 param get "$NS/point_lio" "$p" 2>&1 | tail -1
done

echo
echo "############ 4. velodyne_points 的发布者/订阅者 ############"
timeout 8 ros2 topic info -v "$NS/velodyne_points" 2>&1 \
    | grep -E "Type:|Publisher count:|Subscription count:|node name:|node namespace:" | head -20

echo
echo "############ 5. TF 链 ############"
echo "--- odom -> base_footprint ---"
timeout 6 ros2 run tf2_ros tf2_echo odom base_footprint 2>&1 | head -8
echo "--- odom -> gimbal_yaw_fake ---"
timeout 6 ros2 run tf2_ros tf2_echo odom gimbal_yaw_fake 2>&1 | head -8

echo
echo "############ 6. Nav2 生命周期状态 ############"
for n in controller_server planner_server bt_navigator; do
    printf "%-20s " "$n"
    timeout 5 ros2 lifecycle get "$NS/$n" 2>&1 | tail -1
done

echo
echo "############ 诊断结束 ############"
