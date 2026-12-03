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

#include "armor_solver/armor_solver.hpp"
// std
#include <cmath>
#include <cstddef>
#include <optional>
#include <stdexcept>
// project
#include "armor_solver/armor_solver_node.hpp"
#include "rm_utils/pkaLoggerCenter.hpp"
#include "rm_utils/math/utils.hpp"

namespace pka::auto_aim {

Solver::Solver(std::weak_ptr<rclcpp::Node> n) : node_(n) {
  auto node = node_.lock();

  // 最大跟踪角速度
  max_tracking_v_yaw_ = node->declare_parameter("solver.max_tracking_v_yaw", 6.0);
  // 跳转到下一装甲板的角度阈值
  side_angle_ = node->declare_parameter("solver.side_angle", 15.0);
  // 最小的切换角速度阈值
  min_switching_v_yaw_ = node->declare_parameter("solver.min_switching_v_yaw", 1.0);

  // 补偿器类型
  std::string compenstator_type = node->declare_parameter("solver.compensator_type", "ideal");
  // 创建弹道补偿器
  trajectory_compensator_ = CompensatorFactory::createCompensator(compenstator_type);
  // 迭代次数
  trajectory_compensator_->iteration_times = node->declare_parameter("solver.iteration_times", 20);
  // 弹速
  trajectory_compensator_->velocity = node->declare_parameter("solver.bullet_speed", 20.0);
  // 重力加速度
  trajectory_compensator_->gravity = node->declare_parameter("solver.gravity", 9.8);
  // 阻力
  trajectory_compensator_->resistance = node->declare_parameter("solver.resistance", 0.001);

  // 创建手动补偿器类
  manual_compensator_ = std::make_unique<ManualCompensator>();
  // 初始化参数 angle_offset
  auto angle_offset = node->declare_parameter("solver.angle_offset", std::vector<std::string>{});
  if (!manual_compensator_->updateMapFlow(angle_offset)) {
    PKA_WARN("armor_solver", "Manual compensator update failed!");
  }

  // -------------------------------------------------------
  // 距离分段参数
  // zone1_max_dis: 区间① / ②的分界距离
  // zone2_max_dis: 区间② / ③的分界距离（超出此距离不发布任何指令）
  // -------------------------------------------------------
  zone1_max_dis_ = node->declare_parameter("solver.zone1_max_dis", 3.5);
  zone2_max_dis_ = node->declare_parameter("solver.zone2_max_dis", 6.5);

  // 区间①（近距离，瞄准装甲板）独立参数
  zone1_params_.max_match_distance = node->declare_parameter("solver.zone1.max_match_distance", 99999.0);
  zone1_params_.max_match_yaw_diff = node->declare_parameter("solver.zone1.max_match_yaw_diff", 0.7);
  zone1_params_.prediction_delay   = node->declare_parameter("solver.zone1.prediction_delay",   0.0);
  zone1_params_.controller_delay   = node->declare_parameter("solver.zone1.controller_delay",   0.0);
  zone1_params_.shooting_range_h   = node->declare_parameter("solver.zone1.shooting_range_height", 0.135);
  zone1_params_.shooting_range_w   = node->declare_parameter("solver.zone1.shooting_range_width",  0.135);

  // 区间②（中距离，center_mode）独立参数
  zone2_params_.max_match_distance = node->declare_parameter("solver.zone2.max_match_distance", 99999.0);
  zone2_params_.max_match_yaw_diff = node->declare_parameter("solver.zone2.max_match_yaw_diff", 0.7);
  zone2_params_.prediction_delay   = node->declare_parameter("solver.zone2.prediction_delay",   0.0);
  zone2_params_.controller_delay   = node->declare_parameter("solver.zone2.controller_delay",   0.0);
  zone2_params_.shooting_range_h   = node->declare_parameter("solver.zone2.shooting_range_height", 0.135);
  zone2_params_.shooting_range_w   = node->declare_parameter("solver.zone2.shooting_range_width",  0.135);
  zone2_params_.center_yaw         = node->declare_parameter("solver.zone2.center_yaw", 0.215);

  // 初始化状态为跟踪装甲板
  state = State::TRACKING_ARMOR;
  overflow_count_ = 0;
  transfer_thresh_ = 5;

  node.reset();
}

// -------------------------------------------------------
// 根据目标整车中心距离判断所在区间
// -------------------------------------------------------
DistanceZone Solver::classifyZone(double distance) const noexcept {
  if (distance < zone1_max_dis_) {
    return DistanceZone::ZONE1;
  } else if (distance < zone2_max_dis_) {
    return DistanceZone::ZONE2;
  } else {
    return DistanceZone::ZONE3;
  }
}

std::optional<rm_interfaces::msg::GimbalCmd> Solver::solve(
  const rm_interfaces::msg::Target &target,
  const rclcpp::Time &current_time,
  std::shared_ptr<tf2_ros::Buffer> tf2_buffer_,
  double &out_max_match_distance,
  double &out_max_match_yaw_diff)
{
  // Get newest parameters
  // 获得最新的参数
  try {
    auto node = node_.lock();
    max_tracking_v_yaw_  = node->get_parameter("solver.max_tracking_v_yaw").as_double();
    side_angle_          = node->get_parameter("solver.side_angle").as_double();
    min_switching_v_yaw_ = node->get_parameter("solver.min_switching_v_yaw").as_double();

    // 距离分段边界（支持运行时动态生效）
    zone1_max_dis_ = node->get_parameter("solver.zone1_max_dis").as_double();
    zone2_max_dis_ = node->get_parameter("solver.zone2_max_dis").as_double();

    // zone1 参数
    zone1_params_.max_match_distance = node->get_parameter("solver.zone1.max_match_distance").as_double();
    zone1_params_.max_match_yaw_diff = node->get_parameter("solver.zone1.max_match_yaw_diff").as_double();
    zone1_params_.prediction_delay   = node->get_parameter("solver.zone1.prediction_delay").as_double();
    zone1_params_.controller_delay   = node->get_parameter("solver.zone1.controller_delay").as_double();
    zone1_params_.shooting_range_h   = node->get_parameter("solver.zone1.shooting_range_height").as_double();
    zone1_params_.shooting_range_w   = node->get_parameter("solver.zone1.shooting_range_width").as_double();

    // zone2 参数
    zone2_params_.max_match_distance = node->get_parameter("solver.zone2.max_match_distance").as_double();
    zone2_params_.max_match_yaw_diff = node->get_parameter("solver.zone2.max_match_yaw_diff").as_double();
    zone2_params_.prediction_delay   = node->get_parameter("solver.zone2.prediction_delay").as_double();
    zone2_params_.controller_delay   = node->get_parameter("solver.zone2.controller_delay").as_double();
    zone2_params_.shooting_range_h   = node->get_parameter("solver.zone2.shooting_range_height").as_double();
    zone2_params_.shooting_range_w   = node->get_parameter("solver.zone2.shooting_range_width").as_double();
    zone2_params_.center_yaw         = node->get_parameter("solver.zone2.center_yaw").as_double();

    node.reset();
  } catch (const std::runtime_error &e) {
    PKA_ERROR("armor_solver", "{}", e.what());
  }

  // Get current roll, yaw and pitch of gimbal
  // 获得云台最近的roll、yaw和pitch
  try {
    auto gimbal_tf = tf2_buffer_->lookupTransform(
      target.header.frame_id, "gimbal_link", tf2::TimePointZero);
    auto msg_q = gimbal_tf.transform.rotation;
    tf2::Quaternion tf_q;
    tf2::fromMsg(msg_q, tf_q);
    tf2::Matrix3x3(tf_q).getRPY(rpy_[0], rpy_[1], rpy_[2]);
    rpy_[1] = -rpy_[1];
  } catch (tf2::TransformException &ex) {
    PKA_ERROR("armor_solver", "{}", ex.what());
    throw ex;
  }

  // -------------------------------------------------------
  // 判断距离区间
  // 使用整车中心的原始位置（预测前）计算距离用于区间分类，
  // 保证区间判断不受预测延时影响。
  // -------------------------------------------------------
  Eigen::Vector3d raw_center(target.position.x, target.position.y, target.position.z);
  double raw_dis = raw_center.norm();
  DistanceZone zone = classifyZone(raw_dis);

  // -------------------------------------------------------
  // 区间③：超远距离，不发布任何指令
  // -------------------------------------------------------
  if (zone == DistanceZone::ZONE3) {
    PKA_DEBUG("armor_solver", "ZONE3: distance={:.2f} >= zone2_max_dis={:.2f}, skip publish.",
              raw_dis, zone2_max_dis_);
    // 输出 tracker 参数（使用全局默认值，tracker 照常运行但 solver 不发布）
    out_max_match_distance = zone1_params_.max_match_distance;
    out_max_match_yaw_diff = zone1_params_.max_match_yaw_diff;
    return std::nullopt;
  }

  // 根据区间选取本次解算使用的参数集
  const ZoneParams &zone_params = (zone == DistanceZone::ZONE1) ? zone1_params_ : zone2_params_;

  // 将区间对应的 tracker 匹配参数通过引用传回给 node（用于动态注入 tracker）
  out_max_match_distance = zone_params.max_match_distance;
  out_max_match_yaw_diff = zone_params.max_match_yaw_diff;

  // 使用区间参数中的延时和射击窗口
  double prediction_delay  = zone_params.prediction_delay;
  double controller_delay  = zone_params.controller_delay;
  double shooting_range_w  = zone_params.shooting_range_w;
  double shooting_range_h  = zone_params.shooting_range_h;

  // Use flying time to approximately predict the position of target
  // 使用飞行时间大致预测目标的位置
  Eigen::Vector3d target_position(target.position.x, target.position.y, target.position.z);
  double target_yaw = target.yaw;
  // 计算飞行时间
  double flying_time = trajectory_compensator_->getFlyingTime(target_position);

  double dt = (current_time - rclcpp::Time(target.header.stamp)).seconds()
              + flying_time + prediction_delay;
  target_position.x() += dt * target.velocity.x;
  target_position.y() += dt * target.velocity.y;
  target_position.z() += dt * target.velocity.z;
  target_yaw += dt * target.v_yaw;

  // Choose the best armor to shoot
  // 选择最好的装甲板击打
  std::vector<Eigen::Vector3d> armor_positions = getArmorPositions(
    target_position, target_yaw,
    target.radius_1, target.radius_2,
    target.d_zc, target.d_za,
    target.armors_num);
  int idx = selectBestArmor(
    armor_positions, target_position, target_yaw, target.v_yaw, target.armors_num);
  Eigen::Vector3d front_armor_pos = armor_positions.at(idx);

  if (front_armor_pos.norm() < 0.1) {
    throw std::runtime_error("No valid armor to shoot");
  }

  // -------------------------------------------------------
  // 区间②：中距离，强制 center_mode，瞄准整车中心
  // 与原 center_mode 实现完全一致，仅参数来源改为 zone2_params_
  // -------------------------------------------------------
  if (zone == DistanceZone::ZONE2) {
    PKA_DEBUG("armor_solver", "ZONE2 (center_mode): distance={:.2f}", raw_dis);

    // 应用 controller_delay 补偿后的位置用于解算指向角
    if (controller_delay != 0) {
      target_position.x() += controller_delay * target.velocity.x;
      target_position.y() += controller_delay * target.velocity.y;
      target_position.z() += controller_delay * target.velocity.z;
      double target_yaw_delayed = target_yaw + controller_delay * target.v_yaw;
      armor_positions = getArmorPositions(
        target_position, target_yaw_delayed,
        target.radius_1, target.radius_2,
        target.d_zc, target.d_za,
        target.armors_num);
      front_armor_pos = armor_positions.at(idx);
      target_yaw = target_yaw_delayed;
    }

    // 解算指向整车中心的 yaw/pitch
    double center_yaw_cmd, center_pitch_cmd;
    calcYawAndPitch(target_position, rpy_, center_yaw_cmd, center_pitch_cmd);

    // 手动补偿
    auto angle_offset_val = manual_compensator_->angleHardCorrect(
      target_position.head(2).norm(), target_position.z());
    double pitch_offset = angle_offset_val[0] * M_PI / 180.0;
    double yaw_offset   = angle_offset_val[1] * M_PI / 180.0;
    double cmd_pitch = center_pitch_cmd + pitch_offset;
    double cmd_yaw   = angles::normalize_angle(center_yaw_cmd + yaw_offset);

    rm_interfaces::msg::GimbalCmd gimbal_cmd;
    gimbal_cmd.header    = target.header;
    gimbal_cmd.distance  = target_position.norm();
    gimbal_cmd.yaw       = cmd_yaw   * 180.0 / M_PI;
    gimbal_cmd.pitch     = cmd_pitch * 180.0 / M_PI;
    gimbal_cmd.yaw_diff  = (cmd_yaw   - rpy_[2]) * 180.0 / M_PI;
    gimbal_cmd.pitch_diff= (cmd_pitch - rpy_[1]) * 180.0 / M_PI;

    // 开火判断：云台 yaw 误差在 center_yaw 以内
    double predicted_target_yaw = target.yaw + dt * target.v_yaw;
    if (controller_delay != 0) {
      predicted_target_yaw += controller_delay * target.v_yaw;
    }
    bool in_yaw_range = std::abs(
      angles::normalize_angle(rpy_[2] - predicted_target_yaw)) <= zone2_params_.center_yaw;
    gimbal_cmd.fire_advice = in_yaw_range;

    return gimbal_cmd;
  }

  // -------------------------------------------------------
  // 区间①：近距离，正常模式（TRACKING_ARMOR / TRACKING_CENTER 状态机）
  // 与原正常模式实现完全一致，仅射击窗口使用 zone1 参数
  // -------------------------------------------------------
  PKA_DEBUG("armor_solver", "ZONE1 (tracking_armor): distance={:.2f}", raw_dis);

  auto chosen_armor_position = front_armor_pos;

  // Calculate yaw, pitch, distance
  double yaw, pitch;
  calcYawAndPitch(chosen_armor_position, rpy_, yaw, pitch);
  double distance = chosen_armor_position.norm();

  // Initialize gimbal_cmd
  rm_interfaces::msg::GimbalCmd gimbal_cmd;
  gimbal_cmd.header   = target.header;
  gimbal_cmd.distance = distance;
  gimbal_cmd.fire_advice = isOnTarget(
    rpy_[2], rpy_[1], yaw, pitch, distance, shooting_range_w, shooting_range_h);

  switch (state) {
    case TRACKING_ARMOR: {
      // 如果目标转速大于阈值转速超过五次，云台不跟随
      if (std::abs(target.v_yaw) > max_tracking_v_yaw_) {
        overflow_count_++;
      } else {
        overflow_count_ = 0;
      }

      if (overflow_count_ > transfer_thresh_) {
        state = TRACKING_CENTER;
      }

      if (controller_delay != 0) {
        target_position.x() += controller_delay * target.velocity.x;
        target_position.y() += controller_delay * target.velocity.y;
        target_position.z() += controller_delay * target.velocity.z;
        target_yaw += controller_delay * target.v_yaw;
        armor_positions = getArmorPositions(target_position,
                                            target_yaw,
                                            target.radius_1,
                                            target.radius_2,
                                            target.d_zc,
                                            target.d_za,
                                            target.armors_num);
        chosen_armor_position = armor_positions.at(idx);
        gimbal_cmd.distance = chosen_armor_position.norm();
        if (chosen_armor_position.norm() < 0.1) {
          throw std::runtime_error("No valid armor to shoot");
        }
        calcYawAndPitch(chosen_armor_position, rpy_, yaw, pitch);
      }
      break;
    }
    // 如果为瞄准中心模式（内部状态机版本，由 max_tracking_v_yaw 触发）
    case TRACKING_CENTER: {
      if (std::abs(target.v_yaw) < max_tracking_v_yaw_) {
        overflow_count_++;
      } else {
        overflow_count_ = 0;
      }

      if (overflow_count_ > transfer_thresh_) {
        state = TRACKING_ARMOR;
        overflow_count_ = 0;
      }
      // 瞄准中心时持续开火
      gimbal_cmd.fire_advice = true;
      calcYawAndPitch(target_position, rpy_, yaw, pitch);
      gimbal_cmd.distance = target_position.norm();
      break;
    }
  }

  // Compensate angle by angle_offset_map
  // 按angle_offset_map补偿角度
  auto angle_offset = manual_compensator_->angleHardCorrect(
    target_position.head(2).norm(), target_position.z());
  double pitch_offset = angle_offset[0] * M_PI / 180.0;
  double yaw_offset   = angle_offset[1] * M_PI / 180.0;
  double cmd_pitch = pitch + pitch_offset;
  double cmd_yaw   = angles::normalize_angle(yaw + yaw_offset);

  gimbal_cmd.yaw        = cmd_yaw   * 180.0 / M_PI;
  gimbal_cmd.pitch      = cmd_pitch * 180.0 / M_PI;
  gimbal_cmd.yaw_diff   = (cmd_yaw   - rpy_[2]) * 180.0 / M_PI;
  gimbal_cmd.pitch_diff = (cmd_pitch - rpy_[1]) * 180.0 / M_PI;

  return gimbal_cmd;
}

bool Solver::isOnTarget(const double cur_yaw,
                        const double cur_pitch,
                        const double target_yaw,
                        const double target_pitch,
                        const double distance,
                        const double shooting_range_w,
                        const double shooting_range_h) const noexcept {
  double shooting_range_yaw   = std::abs(atan2(shooting_range_w / 2, distance));
  double shooting_range_pitch = std::abs(atan2(shooting_range_h / 2, distance));
  // 至少保证 1 度的射击窗口，防止距离过大时窗口退化为零
  shooting_range_yaw   = std::max(shooting_range_yaw,   1.0 * M_PI / 180.0);
  shooting_range_pitch = std::max(shooting_range_pitch, 1.0 * M_PI / 180.0);
  if (std::abs(cur_yaw   - target_yaw)   < shooting_range_yaw &&
      std::abs(cur_pitch - target_pitch) < shooting_range_pitch) {
    return true;
  }
  return false;
}

std::vector<Eigen::Vector3d> Solver::getArmorPositions(const Eigen::Vector3d &target_center,
                                                       const double target_yaw,
                                                       const double r1,
                                                       const double r2,
                                                       const double d_zc,
                                                       const double d_za,
                                                       const size_t armors_num) const noexcept {
  auto armor_positions = std::vector<Eigen::Vector3d>(armors_num, Eigen::Vector3d::Zero());
  bool is_current_pair = true;
  double r = 0., target_dz = 0.;
  for (size_t i = 0; i < armors_num; i++) {
    double temp_yaw = target_yaw + i * (2 * M_PI / armors_num);
    if (armors_num == 4) {
      r = is_current_pair ? r1 : r2;
      target_dz = d_zc + (is_current_pair ? 0 : d_za);
      is_current_pair = !is_current_pair;
    } else {
      r = r1;
      target_dz = d_zc;
    }
    armor_positions[i] =
      target_center + Eigen::Vector3d(-r * cos(temp_yaw), -r * sin(temp_yaw), target_dz);
  }
  return armor_positions;
}

int Solver::selectBestArmor(const std::vector<Eigen::Vector3d> &armor_positions,
                            const Eigen::Vector3d &target_center,
                            const double target_yaw,
                            const double target_v_yaw,
                            const size_t armors_num) const noexcept {
  double alpha = std::atan2(target_center.y(), target_center.x());
  double beta  = target_yaw;

  // clang-format off
  Eigen::Matrix2d R_odom2center;
  Eigen::Matrix2d R_odom2armor;
  R_odom2center << std::cos(alpha), std::sin(alpha),
                  -std::sin(alpha), std::cos(alpha);
  R_odom2armor  << std::cos(beta), std::sin(beta),
                  -std::sin(beta), std::cos(beta);
  // clang-format on
  Eigen::Matrix2d R_center2armor = R_odom2center.transpose() * R_odom2armor;

  double decision_angle = -std::asin(R_center2armor(0, 1));
  double theta = (target_v_yaw > 0 ? side_angle_ : -side_angle_) / 180.0 * M_PI;

  if (std::abs(target_v_yaw) < min_switching_v_yaw_) {
    theta = 0;
  }

  double temp_angle = decision_angle + M_PI / armors_num - theta;

  if (temp_angle < 0) {
    temp_angle += 2 * M_PI;
  }

  int selected_id = static_cast<int>(temp_angle / (2 * M_PI / armors_num));
  return selected_id;
}

void Solver::calcYawAndPitch(const Eigen::Vector3d &p,
                             const std::array<double, 3> rpy,
                             double &yaw,
                             double &pitch) const noexcept {
  yaw   = atan2(p.y(), p.x());
  pitch = atan2(p.z(), p.head(2).norm());

  if (double temp_pitch = pitch; trajectory_compensator_->compensate(p, temp_pitch)) {
    pitch = temp_pitch;
  }
}

std::vector<std::pair<double, double>> Solver::getTrajectory() const noexcept {
  auto trajectory = trajectory_compensator_->getTrajectory(15, rpy_[1]);
  for (auto &p : trajectory) {
    double x = p.first;
    double y = p.second;
    p.first  = x * cos(rpy_[1]) + y * sin(rpy_[1]);
    p.second = -x * sin(rpy_[1]) + y * cos(rpy_[1]);
  }
  return trajectory;
}

}  // namespace pka::auto_aim