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

echo "############ 0. Gazebo 是否在运行 ############"
if timeout 5 ign service -l 2>/dev/null | grep -q "^/world/"; then
    echo "✓ 检测到运行中的 Gazebo"
    GZ_RUNNING=1
else
    echo "⚠️ 没检测到运行中的 Gazebo —— 请先在另一个终端跑 bash run_sim.sh，"
    echo "   等 Gazebo 窗口出现、且那侧打印 [run_sim] 已自动开始仿真 之后，再执行本脚本。"
    GZ_RUNNING=0
fi

echo
echo "############ 1. 仿真时钟是否在推进（判断世界是否处于暂停）############"
a=$(timeout 8 ros2 topic echo /clock --field clock.sec --once 2>/dev/null | tail -1)
sleep 2
b=$(timeout 8 ros2 topic echo /clock --field clock.sec --once 2>/dev/null | tail -1)
echo "第一次 clock.sec = ${a:-（读不到）}"
echo "2 秒后 clock.sec = ${b:-（读不到）}"
if [[ -z "$a" && -z "$b" ]]; then
    if [[ "${GZ_RUNNING:-0}" == "1" ]]; then
        echo "→ Gazebo 在跑但暂时读不到 /clock（刚启动时可能还没开始发），可稍后重跑本脚本"
    else
        echo "→ 读不到 /clock：Gazebo 没在运行，本脚本其余结论不可信"
    fi
elif [[ "$a" == "$b" ]]; then
    echo "→ 时钟停在同一个值：世界处于【暂停】状态（需点「启动」，run_sim.sh 已会自动做）"
else
    echo "→ 仿真时间在推进：世界没有暂停，传感器不出数据另有原因"
fi

echo
echo "############ 2. Gazebo 内部传感器话题（是否注册成功）############"
timeout 15 ign topic -l 2>/dev/null | grep -iE "mid360|imu|scan|points|camera" | sort || true
echo "（以上为空 = 传感器话题根本没在 Gazebo 里创建出来）"

echo
echo "############ 3. Gazebo 侧各传感器话题是否有数据 ############"
mapfile -t sensor_topics < <(timeout 15 ign topic -l 2>/dev/null | grep -iE "mid360.*(imu|points|scan)")
if [[ ${#sensor_topics[@]} -eq 0 ]]; then
    echo "（没有可测的传感器话题）"
else
    for t in "${sensor_topics[@]}"; do
        printf "%-100s " "$t"
        if timeout 8 ign topic -e -t "$t" -n 1 >/dev/null 2>&1; then
            echo "【有数据】"
        else
            echo "【无数据】"
        fi
    done
fi

echo
echo "############ 4. 渲染能力（gpu_lidar 依赖它）############"
printf "/dev/dri 下的设备: "
ls /dev/dri 2>/dev/null | tr '\n' ' '
echo
timeout 10 glxinfo -B 2>/dev/null | grep -E "OpenGL renderer|OpenGL version|Device:" \
    || echo "  glxinfo 不可用（如需此信息：sudo apt install mesa-utils 后重跑本脚本）"

echo
echo "############ 5. 世界相关服务 ############"
timeout 10 ign service -l 2>/dev/null | grep -E "^/world" | head -10 || true

echo
echo "############ 诊断结束 ############"
