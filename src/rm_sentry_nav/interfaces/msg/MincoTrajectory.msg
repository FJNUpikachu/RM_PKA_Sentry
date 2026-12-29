# MincoTrajectory.msg
# 用于在 MINCO Smoother 和 MPC Controller 之间传输多项式轨迹
#
# 每段包含 x 和 y 两个五次多项式。
# 每轴的六个系数按 [c5, c4, c3, c2, c1, c0] 排列。

# 消息头，包含时间戳和坐标系
std_msgs/Header header

# 轨迹唯一标识符（用于匹配请求/响应，或检测更新）
uint32 trajectory_id

# 轨迹起始绝对时间（ROS 时间戳）
# Controller 使用此时间计算当前相对时间 t = now - start_time
builtin_interfaces/Time start_time

# 每段轨迹的持续时间数组 (N 段)
float64[] durations

# 每段先存 x 再存 y，共 12 个系数。
float64[] coefficients
