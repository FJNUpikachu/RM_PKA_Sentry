// Copyright Chen Jun 2023. Licensed under the MIT License.
//
// Additional modifications and features by Chengfu Zou, Labor. Licensed under Apache License 2.0.
//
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

#include "armor_solver/armor_solver_node.hpp"

// std
#include <memory>
#include <vector>
// project
#include "armor_solver/motion_model.hpp"
#include "rm_utils/common.hpp"
#include "rm_utils/heartbeat.hpp"

namespace pka::auto_aim {
ArmorSolverNode::ArmorSolverNode(const rclcpp::NodeOptions &options)
: Node("armor_solver", options), solver_(nullptr) {
  // Register logger（注册节点）
  PKA_INFO("armor_solver", "Starting ArmorSolverNode!");

  // 是否为调试模式
  debug_mode_ = this->declare_parameter("debug", true);

  // Tracker
  // max_match_distance 和 max_match_yaw_diff 不再从全局 yaml 读取，
  // 由 solver 每帧根据距离区间（zone1/zone2）动态注入 tracker。
  // 此处使用宽松默认值初始化，确保第一帧解算前 tracker 可正常运行。
  tracker_ = std::make_unique<Tracker>(99999.0, 1.0);
  // 判断为跟踪的阈值
  tracker_->tracking_thres = this->declare_parameter("tracker.tracking_thres", 5);
  // 判断为丢失目标的阈值（度量为丢帧时间）
  lost_time_thres_ = this->declare_parameter("tracker.lost_time_thres", 0.3);

  // 初始化区间动态注入值（宽松默认值，第一帧 solve() 后立即被 zone 参数覆盖）
  current_max_match_distance_ = 99999.0;
  current_max_match_yaw_diff_ = 1.0;

  // -------------------------------------------------------
  // 速度限幅（Velocity Clamp）参数
  // vel_clamp.enable 为总开关：false 时 vel_clamp_frames 强制为 0（关闭限幅）
  // tracker 从 LOST 重新识别后，前 vel_clamp_frames 帧内对 EKF update()
  // 输出的速度分量做硬限幅，防止初始化瞬间异常速度冲量导致云台抽风。
  // -------------------------------------------------------
  vel_clamp_enable_             = this->declare_parameter("vel_clamp.enable",     true);
  int vel_clamp_frames          = this->declare_parameter("vel_clamp.frames",     5);
  tracker_->vel_clamp_linear_max= this->declare_parameter("vel_clamp.linear_max", 3.0);
  tracker_->vel_clamp_yaw_max   = this->declare_parameter("vel_clamp.yaw_max",    4.0);

  // 如果总开关关闭，强制帧数为 0（等价于不限幅）
  tracker_->vel_clamp_frames = vel_clamp_enable_ ? vel_clamp_frames : 0;

  // EKF
  // xa = x_armor, xc = x_robot_center
  // 状态：xc, v_xc, yc, v_yc, zc, v_zc, yaw, v_yaw, r, d_zc
  // 测量：p, y, d, yaw
  auto f = Predict(0.005);
  auto h = Measure();
  // 过程噪声协方差矩阵
  s2qx_   = declare_parameter("ekf.sigma2_q_x",   20.0);
  s2qy_   = declare_parameter("ekf.sigma2_q_y",   20.0);
  s2qz_   = declare_parameter("ekf.sigma2_q_z",   20.0);
  s2qyaw_ = declare_parameter("ekf.sigma2_q_yaw", 100.0);
  s2qr_   = declare_parameter("ekf.sigma2_q_r",   800.0);
  s2qd_zc_= declare_parameter("ekf.sigma2_q_d_zc",800.0);

  auto u_q = [this]() {
    Eigen::Matrix<double, X_N, X_N> q;
    double t = dt_, x = s2qx_, y = s2qy_, z = s2qz_, yaw = s2qyaw_, r = s2qr_, d_zc = s2qd_zc_;
    double q_x_x = pow(t, 4) / 4 * x, q_x_vx = pow(t, 3) / 2 * x, q_vx_vx = pow(t, 2) * x;
    double q_y_y = pow(t, 4) / 4 * y, q_y_vy = pow(t, 3) / 2 * y, q_vy_vy = pow(t, 2) * y;
    double q_z_z = pow(t, 4) / 4 * x, q_z_vz = pow(t, 3) / 2 * x, q_vz_vz = pow(t, 2) * z;
    double q_yaw_yaw   = pow(t, 4) / 4 * yaw, q_yaw_vyaw = pow(t, 3) / 2 * x,
           q_vyaw_vyaw = pow(t, 2) * yaw;
    double q_r    = pow(t, 4) / 4 * r;
    double q_d_zc = pow(t, 4) / 4 * d_zc;
    // clang-format off
    //    xc      v_xc    yc      v_yc    zc      v_zc    yaw         v_yaw       r       d_za
    q <<  q_x_x,  q_x_vx, 0,      0,      0,      0,      0,          0,          0,      0,
          q_x_vx, q_vx_vx,0,      0,      0,      0,      0,          0,          0,      0,
          0,      0,      q_y_y,  q_y_vy, 0,      0,      0,          0,          0,      0,
          0,      0,      q_y_vy, q_vy_vy,0,      0,      0,          0,          0,      0,
          0,      0,      0,      0,      q_z_z,  q_z_vz, 0,          0,          0,      0,
          0,      0,      0,      0,      q_z_vz, q_vz_vz,0,          0,          0,      0,
          0,      0,      0,      0,      0,      0,      q_yaw_yaw,  q_yaw_vyaw, 0,      0,
          0,      0,      0,      0,      0,      0,      q_yaw_vyaw, q_vyaw_vyaw,0,      0,
          0,      0,      0,      0,      0,      0,      0,          0,          q_r,    0,
          0,      0,      0,      0,      0,      0,      0,          0,          0,      q_d_zc;
    // clang-format on
    return q;
  };

  // 测量噪声协方差矩阵
  r_x_   = declare_parameter("ekf.r_x",   0.05);
  r_y_   = declare_parameter("ekf.r_y",   0.05);
  r_z_   = declare_parameter("ekf.r_z",   0.05);
  r_yaw_ = declare_parameter("ekf.r_yaw", 0.02);
  auto u_r = [this](const Eigen::Matrix<double, Z_N, 1> &z) {
    Eigen::Matrix<double, Z_N, Z_N> r;
    // clang-format off
    r << r_x_ * std::abs(z[0]), 0, 0, 0,
         0, r_y_ * std::abs(z[1]), 0, 0,
         0, 0, r_z_ * std::abs(z[2]), 0,
         0, 0, 0, r_yaw_;
    // clang-format on
    return r;
  };

  // 误差估计协方差矩阵
  Eigen::DiagonalMatrix<double, X_N> p0;
  p0.setIdentity();
  tracker_->ekf = std::make_unique<RobotStateEKF>(f, h, u_q, u_r, p0);

  // Subscriber with tf2 message_filter
  tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
    this->get_node_base_interface(), this->get_node_timers_interface());
  tf2_buffer_->setCreateTimerInterface(timer_interface);
  tf2_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);

  armors_sub_.subscribe(this, "armor_detector/armors", rmw_qos_profile_sensor_data);
  target_frame_ = this->declare_parameter("target_frame", "odom");
  tf2_filter_ = std::make_shared<tf2_filter>(armors_sub_,
                                             *tf2_buffer_,
                                             target_frame_,
                                             10,
                                             this->get_node_logging_interface(),
                                             this->get_node_clock_interface(),
                                             std::chrono::duration<int>(1));
  tf2_filter_->registerCallback(&ArmorSolverNode::armorsCallback, this);

  // Measurement publisher (for debug usage)
  measure_pub_ = this->create_publisher<rm_interfaces::msg::Measurement>(
    "armor_solver/measurement", rclcpp::SensorDataQoS());

  // Publisher
  target_pub_ = this->create_publisher<rm_interfaces::msg::Target>(
    "armor_solver/target", rclcpp::SensorDataQoS());
  gimbal_pub_ = this->create_publisher<rm_interfaces::msg::GimbalCmd>(
    "armor_solver/cmd_gimbal", rclcpp::SensorDataQoS());
  // Timer 250 Hz
  pub_timer_ = this->create_wall_timer(std::chrono::milliseconds(4),
                                       std::bind(&ArmorSolverNode::timerCallback, this));
  armor_target_.header.frame_id = "";

  // Enable/Disable Armor Solver
  enable_ = true;
  set_mode_srv_ = this->create_service<rm_interfaces::srv::SetMode>(
    "armor_solver/set_mode",
    std::bind(
      &ArmorSolverNode::setModeCallback, this, std::placeholders::_1, std::placeholders::_2));

  if (debug_mode_) {
    initMarkers();
  }

  // Heartbeat
  heartbeat_ = HeartBeatPublisher::create(this);
}

void ArmorSolverNode::timerCallback()
{
  if (solver_ == nullptr) {
    return;
  }

  if (!enable_) {
    return;
  }

  // Init message
  rm_interfaces::msg::GimbalCmd control_msg;

  // If target never detected
  if (armor_target_.header.frame_id.empty()) {
    control_msg.yaw_diff   = 0;
    control_msg.pitch_diff = 0;
    control_msg.distance   = -1;
    control_msg.pitch      = 0;
    control_msg.yaw        = 0;
    control_msg.fire_advice= false;
    gimbal_pub_->publish(control_msg);
    return;
  }

  // 如果为跟踪状态
  if (armor_target_.tracking) {
    double out_max_match_distance = current_max_match_distance_;
    double out_max_match_yaw_diff = current_max_match_yaw_diff_;

    std::optional<rm_interfaces::msg::GimbalCmd> solve_result;
    try {
      solve_result = solver_->solve(
        armor_target_, this->now(), tf2_buffer_,
        out_max_match_distance, out_max_match_yaw_diff);
    } catch (...) {
      PKA_ERROR("armor_solver", "Something went wrong in solver!");
      control_msg.yaw_diff   = 0;
      control_msg.pitch_diff = 0;
      control_msg.distance   = -1;
      control_msg.fire_advice= false;
      gimbal_pub_->publish(control_msg);
      if (debug_mode_) {
        publishMarkers(armor_target_, control_msg);
      }
      return;
    }

    // -------------------------------------------------------
    // 将 solver 输出的区间匹配参数动态注入 tracker
    // 使 tracker 下一帧使用当前区间对应的 max_match_distance / yaw_diff
    // -------------------------------------------------------
    current_max_match_distance_ = out_max_match_distance;
    current_max_match_yaw_diff_ = out_max_match_yaw_diff;
    tracker_->max_match_distance_ = out_max_match_distance;
    tracker_->max_match_yaw_diff_ = out_max_match_yaw_diff;

    // -------------------------------------------------------
    // ZONE3：solver 返回 nullopt，不发布任何 cmd_gimbal
    // -------------------------------------------------------
    if (!solve_result.has_value()) {
      PKA_DEBUG("armor_solver", "ZONE3: target too far, skipping cmd_gimbal publish.");
      if (debug_mode_) {
        // 构造一个空指令用于 marker 更新（不实际发布）
        rm_interfaces::msg::GimbalCmd dummy_cmd;
        dummy_cmd.fire_advice = false;
        dummy_cmd.distance    = -1;
        publishMarkers(armor_target_, dummy_cmd);
      }
      return;
    }

    control_msg = solve_result.value();
  } else {
    control_msg.yaw_diff   = 0;
    control_msg.pitch_diff = 0;
    control_msg.distance   = -1;
    control_msg.fire_advice= false;
  }

  gimbal_pub_->publish(control_msg);

  if (debug_mode_) {
    publishMarkers(armor_target_, control_msg);
  }
}

void ArmorSolverNode::initMarkers() noexcept
{
  position_marker_.ns   = "position";
  position_marker_.type = visualization_msgs::msg::Marker::SPHERE;
  position_marker_.scale.x = position_marker_.scale.y = position_marker_.scale.z = 0.1;
  position_marker_.color.a = 1.0;
  position_marker_.color.g = 1.0;
  linear_v_marker_.type = visualization_msgs::msg::Marker::ARROW;
  linear_v_marker_.ns   = "linear_v";
  linear_v_marker_.scale.x = 0.03;
  linear_v_marker_.scale.y = 0.05;
  linear_v_marker_.color.a = 1.0;
  linear_v_marker_.color.r = 1.0;
  linear_v_marker_.color.g = 1.0;
  angular_v_marker_.type = visualization_msgs::msg::Marker::ARROW;
  angular_v_marker_.ns   = "angular_v";
  angular_v_marker_.scale.x = 0.03;
  angular_v_marker_.scale.y = 0.05;
  angular_v_marker_.color.a = 1.0;
  angular_v_marker_.color.b = 1.0;
  angular_v_marker_.color.g = 1.0;
  armors_marker_.ns   = "filtered_armors";
  armors_marker_.type = visualization_msgs::msg::Marker::CUBE;
  armors_marker_.scale.x = 0.03;
  armors_marker_.scale.z = 0.125;
  armors_marker_.color.a = 1.0;
  armors_marker_.color.b = 1.0;
  selection_marker_.ns   = "selection";
  selection_marker_.type = visualization_msgs::msg::Marker::SPHERE;
  selection_marker_.scale.x = selection_marker_.scale.y = selection_marker_.scale.z = 0.1;
  selection_marker_.color.a = 1.0;
  selection_marker_.color.g = 1.0;
  selection_marker_.color.r = 1.0;
  trajectory_marker_.ns   = "trajectory";
  trajectory_marker_.type = visualization_msgs::msg::Marker::POINTS;
  trajectory_marker_.scale.x = 0.01;
  trajectory_marker_.scale.y = 0.01;
  trajectory_marker_.color.a = 1.0;
  trajectory_marker_.color.r = 1.0;
  trajectory_marker_.color.g = 0.75;
  trajectory_marker_.color.b = 0.79;
  trajectory_marker_.points.clear();

  marker_pub_ =
    this->create_publisher<visualization_msgs::msg::MarkerArray>("armor_solver/marker", 10);
}

void ArmorSolverNode::armorsCallback(const rm_interfaces::msg::Armors::SharedPtr armors_msg)
{
  // Lazy initialize solver owing to weak_from_this() can't be called in constructor
  if (solver_ == nullptr) {
    solver_ = std::make_unique<Solver>(weak_from_this());
  }

  // Tranform armor position from image frame to world coordinate
  for (auto &armor : armors_msg->armors) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = armors_msg->header;
    ps.pose   = armor.pose;
    try {
      armor.pose = tf2_buffer_->transform(ps, target_frame_).pose;
    } catch (const tf2::TransformException &ex) {
      PKA_ERROR("armor_solver", "Transform error: {}", ex.what());
      return;
    }
  }

  // Filter abnormal armors
  armors_msg->armors.erase(
    std::remove_if(armors_msg->armors.begin(), armors_msg->armors.end(),
                   [](const rm_interfaces::msg::Armor &armor) {
                     return abs(armor.pose.position.z) > 2;
                   }),
    armors_msg->armors.end());

  // Init message
  rm_interfaces::msg::Measurement measure_msg;
  rm_interfaces::msg::Target target_msg;
  rclcpp::Time time = armors_msg->header.stamp;
  target_msg.header.stamp    = time;
  target_msg.header.frame_id = target_frame_;

  // Update tracker
  if (tracker_->tracker_state == Tracker::LOST) {
    tracker_->init(armors_msg);
    target_msg.tracking = false;
  } else {
    dt_ = (time - last_time_).seconds();
    tracker_->lost_thres = std::abs(static_cast<int>(lost_time_thres_ / dt_));
    if (tracker_->tracked_id == "outpost") {
      tracker_->ekf->setPredictFunc(Predict{dt_, MotionModel::CONSTANT_ROTATION});
    } else {
      tracker_->ekf->setPredictFunc(Predict{dt_, MotionModel::CONSTANT_VEL_ROT});
    }

    tracker_->update(armors_msg);
    // Publish measurement
    measure_msg.x   = tracker_->measurement(0);
    measure_msg.y   = tracker_->measurement(1);
    measure_msg.z   = tracker_->measurement(2);
    measure_msg.yaw = tracker_->measurement(3);
    measure_pub_->publish(measure_msg);

    if (tracker_->tracker_state == Tracker::DETECTING) {
      target_msg.tracking = false;
    } else if (tracker_->tracker_state == Tracker::TRACKING ||
               tracker_->tracker_state == Tracker::TEMP_LOST) {
      target_msg.tracking = true;
      const auto &state = tracker_->target_state;
      target_msg.id          = tracker_->tracked_id;
      target_msg.armors_num  = static_cast<int>(tracker_->tracked_armors_num);
      target_msg.position.x  = state(0);
      target_msg.velocity.x  = state(1);
      target_msg.position.y  = state(2);
      target_msg.velocity.y  = state(3);
      target_msg.position.z  = state(4);
      target_msg.velocity.z  = state(5);
      target_msg.yaw         = state(6);
      target_msg.v_yaw       = state(7);
      target_msg.radius_1    = state(8);
      target_msg.radius_2    = tracker_->another_r;
      target_msg.d_zc        = state(9);
      target_msg.d_za        = tracker_->d_za;
    }
  }

  // Store and Publish the target_msg
  armor_target_ = target_msg;
  target_pub_->publish(target_msg);

  last_time_ = time;
}

void ArmorSolverNode::publishMarkers(const rm_interfaces::msg::Target &target_msg,
                                     const rm_interfaces::msg::GimbalCmd &gimbal_cmd) noexcept {
  position_marker_.header  = target_msg.header;
  linear_v_marker_.header  = target_msg.header;
  angular_v_marker_.header = target_msg.header;
  armors_marker_.header    = target_msg.header;
  selection_marker_.header = target_msg.header;
  trajectory_marker_.header= target_msg.header;

  visualization_msgs::msg::MarkerArray marker_array;

  if (target_msg.tracking) {
    double yaw = target_msg.yaw, r1 = target_msg.radius_1, r2 = target_msg.radius_2;
    double xc = target_msg.position.x, yc = target_msg.position.y, zc = target_msg.position.z;
    double vx = target_msg.velocity.x, vy = target_msg.velocity.y, vz = target_msg.velocity.z;
    double d_za = target_msg.d_za, d_zc = target_msg.d_zc;
    position_marker_.action = visualization_msgs::msg::Marker::ADD;
    position_marker_.pose.position.x = xc;
    position_marker_.pose.position.y = yc;
    position_marker_.pose.position.z = zc;

    linear_v_marker_.action = visualization_msgs::msg::Marker::ADD;
    linear_v_marker_.points.clear();
    linear_v_marker_.points.emplace_back(position_marker_.pose.position);
    geometry_msgs::msg::Point arrow_end = position_marker_.pose.position;
    arrow_end.x += vx;
    arrow_end.y += vy;
    arrow_end.z += vz;
    linear_v_marker_.points.emplace_back(arrow_end);

    angular_v_marker_.action = visualization_msgs::msg::Marker::ADD;
    angular_v_marker_.points.clear();
    angular_v_marker_.points.emplace_back(position_marker_.pose.position);
    arrow_end = position_marker_.pose.position;
    arrow_end.z += target_msg.v_yaw / M_PI;
    angular_v_marker_.points.emplace_back(arrow_end);

    armors_marker_.action  = visualization_msgs::msg::Marker::ADD;
    armors_marker_.scale.y = tracker_->tracked_armor.type == "small" ? 0.135 : 0.23;
    bool is_current_pair = true;
    size_t a_n = target_msg.armors_num;
    geometry_msgs::msg::Point p_a;
    double r = 0;
    for (size_t i = 0; i < a_n; i++) {
      double tmp_yaw = yaw + i * (2 * M_PI / a_n);
      if (a_n == 4) {
        r = is_current_pair ? r1 : r2;
        p_a.z = zc + d_zc + (is_current_pair ? 0 : d_za);
        is_current_pair = !is_current_pair;
      } else {
        r = r1;
        p_a.z = zc;
      }
      p_a.x = xc - r * cos(tmp_yaw);
      p_a.y = yc - r * sin(tmp_yaw);

      armors_marker_.id = i;
      armors_marker_.pose.position = p_a;
      tf2::Quaternion q;
      q.setRPY(0, target_msg.id == "outpost" ? -0.2618 : 0.2618, tmp_yaw);
      armors_marker_.pose.orientation = tf2::toMsg(q);
      marker_array.markers.emplace_back(armors_marker_);
    }

    selection_marker_.action = visualization_msgs::msg::Marker::ADD;
    selection_marker_.points.clear();
    selection_marker_.pose.position.y = gimbal_cmd.distance * sin(gimbal_cmd.yaw   * M_PI / 180.0);
    selection_marker_.pose.position.x = gimbal_cmd.distance * cos(gimbal_cmd.yaw   * M_PI / 180.0);
    selection_marker_.pose.position.z = gimbal_cmd.distance * sin(gimbal_cmd.pitch * M_PI / 180.0);

    trajectory_marker_.action = visualization_msgs::msg::Marker::ADD;
    trajectory_marker_.points.clear();
    trajectory_marker_.header.frame_id = "gimbal_link";
    for (const auto &point : solver_->getTrajectory()) {
      geometry_msgs::msg::Point p;
      p.x = point.first;
      p.z = point.second;
      trajectory_marker_.points.emplace_back(p);
    }
    if (gimbal_cmd.fire_advice) {
      trajectory_marker_.color.r = 0;
      trajectory_marker_.color.g = 1;
      trajectory_marker_.color.b = 0;
    } else {
      trajectory_marker_.color.r = 1;
      trajectory_marker_.color.g = 1;
      trajectory_marker_.color.b = 1;
    }
  } else {
    position_marker_.action  = visualization_msgs::msg::Marker::DELETE;
    linear_v_marker_.action  = visualization_msgs::msg::Marker::DELETE;
    angular_v_marker_.action = visualization_msgs::msg::Marker::DELETE;
    armors_marker_.action    = visualization_msgs::msg::Marker::DELETE;
    trajectory_marker_.action= visualization_msgs::msg::Marker::DELETE;
    selection_marker_.action = visualization_msgs::msg::Marker::DELETE;
  }

  marker_array.markers.emplace_back(position_marker_);
  marker_array.markers.emplace_back(trajectory_marker_);
  marker_array.markers.emplace_back(linear_v_marker_);
  marker_array.markers.emplace_back(angular_v_marker_);
  marker_array.markers.emplace_back(armors_marker_);
  marker_array.markers.emplace_back(selection_marker_);
  marker_pub_->publish(marker_array);
}

void ArmorSolverNode::setModeCallback(
  const std::shared_ptr<rm_interfaces::srv::SetMode::Request> request,
  std::shared_ptr<rm_interfaces::srv::SetMode::Response> response) {
  response->success = true;

  VisionMode mode = static_cast<VisionMode>(request->mode);
  std::string mode_name = visionModeToString(mode);
  if (mode_name == "UNKNOWN") {
    PKA_ERROR("armor_solver", "Invalid mode: {}", request->mode);
    return;
  }

  switch (mode) {
    case VisionMode::AUTO_AIM_RED:
    case VisionMode::AUTO_AIM_BLUE: {
      enable_ = true;
      break;
    }
    default: {
      enable_ = false;
      break;
    }
  }

  PKA_WARN("armor_solver", "Set Mode to {}", visionModeToString(mode));
}

}  // namespace pka::auto_aim

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(pka::auto_aim::ArmorSolverNode)