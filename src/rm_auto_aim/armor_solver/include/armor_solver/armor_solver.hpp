// Created by Chengfu Zou
// Maintained by Chengfu Zou, Labor
// Copyright (C) FYT Vision Group. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef ARMOR_SOLVER_SOLVER_HPP_
#define ARMOR_SOLVER_SOLVER_HPP_

// std
#include <memory>
// ros2
#include <tf2_ros/buffer.h>
#include <angles/angles.h>

#include <rclcpp/time.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
// 3rd party
#include <Eigen/Dense>
// project
#include "rm_interfaces/msg/gimbal_cmd.hpp"
#include "rm_interfaces/msg/target.hpp"
#include "rm_utils/math/trajectory_compensator.hpp"
#include "rm_utils/math/manual_compensator.hpp"

namespace pka::auto_aim {

// -------------------------------------------------------
// 距离分段区间参数结构体
// 每个区间拥有独立的 tracker 匹配参数、延时参数和射击窗口参数
// -------------------------------------------------------
struct ZoneParams {
  double max_match_distance{99999.0};
  double max_match_yaw_diff{0.7};
  double prediction_delay{0.0};
  double controller_delay{0.0};
  double shooting_range_h{0.135};
  double shooting_range_w{0.135};
  // 仅 zone2（center_mode 区间）使用
  double center_yaw{0.215};
};

// -------------------------------------------------------
// 距离分段模式枚举
// ZONE1：近距离，瞄准装甲板（内部状态机正常运行）
// ZONE2：中距离，强制 center_mode，瞄准整车中心
// ZONE3：超远距离，不发布任何指令
// -------------------------------------------------------
enum class DistanceZone { ZONE1 = 1, ZONE2 = 2, ZONE3 = 3 };

// Solver class used to solve the gimbal command from tracked target
// Solver类用于求解云台跟踪目标的指令
class Solver {
public:
  explicit Solver(std::weak_ptr<rclcpp::Node> node);
  ~Solver() = default;

  // Solve the gimbal command from tracked target
  // 解算跟踪目标的 gimbal 命令
  // 返回值：
  //   有效指令 → GimbalCmd（正常填充）
  //   ZONE3（超远距离）→ std::nullopt（调用方不应发布任何指令）
  // Throw: tf2::TransformException if the transform from "odom" to "gimbal_link" is not available
  std::optional<rm_interfaces::msg::GimbalCmd> solve(
    const rm_interfaces::msg::Target &target_msg,
    const rclcpp::Time &current_time,
    std::shared_ptr<tf2_ros::Buffer> tf2_buffer_,
    double &out_max_match_distance,
    double &out_max_match_yaw_diff);

  // 状态枚举
  /*
  跟踪装甲板：0
  跟踪机器人中心：1
  */
  enum State { TRACKING_ARMOR = 0, TRACKING_CENTER = 1 } state;

  std::vector<std::pair<double, double>> getTrajectory() const noexcept;

private:
  // 根据目标距离判断所在区间
  DistanceZone classifyZone(double distance) const noexcept;

  // Get the armor positions from the target robot
  std::vector<Eigen::Vector3d> getArmorPositions(const Eigen::Vector3d &target_center,
                                                 const double yaw,
                                                 const double r1,
                                                 const double r2,
                                                 const double d_zc,
                                                 const double d_za,
                                                 const size_t armors_num) const noexcept;

  // Select the best armor to shoot
  // Return: selected idx in {0, 1, ..., armors_num - 1}
  int selectBestArmor(const std::vector<Eigen::Vector3d> &armor_positions,
                      const Eigen::Vector3d &target_center,
                      const double target_yaw,
                      const double target_v_yaw,
                      const size_t armors_num) const noexcept;

  void calcYawAndPitch(const Eigen::Vector3d &p,
                       const std::array<double, 3> rpy,
                       double &yaw,
                       double &pitch) const noexcept;

  bool isOnTarget(const double cur_yaw,
                  const double cur_pitch,
                  const double target_yaw,
                  const double target_pitch,
                  const double distance,
                  const double shooting_range_w,
                  const double shooting_range_h) const noexcept;

  std::unique_ptr<TrajectoryCompensator> trajectory_compensator_;
  std::unique_ptr<ManualCompensator> manual_compensator_;

  std::array<double, 3> rpy_;

  double max_tracking_v_yaw_;
  int overflow_count_;
  int transfer_thresh_;

  double side_angle_;
  double min_switching_v_yaw_;

  // -------------------------------------------------------
  // 距离分段参数
  // zone1_max_dis: 区间①和②的分界距离
  // zone2_max_dis: 区间②和③的分界距离（超出不发布指令）
  // zone1_params_: 区间①独立参数
  // zone2_params_: 区间②独立参数（含 center_yaw）
  // -------------------------------------------------------
  double zone1_max_dis_;
  double zone2_max_dis_;
  ZoneParams zone1_params_;
  ZoneParams zone2_params_;

  std::weak_ptr<rclcpp::Node> node_;
};
}  // namespace pka::auto_aim
#endif  // ARMOR_SOLVER_SOLVER_HPP_