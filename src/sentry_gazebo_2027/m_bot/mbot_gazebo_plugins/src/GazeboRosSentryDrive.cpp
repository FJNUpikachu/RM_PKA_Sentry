#include <mbot_gazebo_plugins/GazeboRosSentryDrive.hpp>

#include <algorithm>
#include <cmath>
#include <functional>

#include <gazebo/common/Events.hh>

namespace gazebo
{
GZ_REGISTER_MODEL_PLUGIN(GazeboRosSentryDrive)

void GazeboRosSentryDrive::Load(physics::ModelPtr model, sdf::ElementPtr sdf)
{
  model_ = model;
  node_ = gazebo_ros::Node::Get(sdf);
  if (!node_) {
    gzerr << "[GazeboRosSentryDrive] Unable to create ROS 2 node\n";
    return;
  }

  auto read_string = [&sdf](const std::string & name, const std::string & fallback) {
      return sdf->HasElement(name) ? sdf->Get<std::string>(name) : fallback;
    };
  auto read_double = [&sdf](const std::string & name, double fallback) {
      return sdf->HasElement(name) ? sdf->Get<double>(name) : fallback;
    };

  const std::string cmd_topic = read_string("cmd_topic", "/cmd_vel");
  const std::string fold_topic = read_string("fold_topic", "/fold");
  const std::string js_topic = read_string("joint_state_topic", "/joint_states");
  const std::string root_link_name = read_string("root_link", "base_footprint");
  yaw_joint_name_ = read_string("yaw_joint", "chassis_joint");

  max_lin_vel_ = read_double("max_linear_vel", 3.5);
  max_ang_vel_ = read_double("max_angular_vel", 10.0);
  max_lin_acc_ = read_double("max_linear_acc", 6.0);
  max_ang_acc_ = read_double("max_angular_acc", 12.0);
  cmd_timeout_ = read_double("cmd_timeout", 0.5);
  wheel_radius_ = read_double("wheel_radius", 0.076);
  wheel_arm_ = read_double("wheel_arm", 0.2615);
  yaw_kp_ = read_double("yaw_kp", 8.0);
  yaw_max_vel_ = read_double("yaw_max_vel", 4.0);
  yaw_max_acc_ = read_double("yaw_max_acc", 12.0);
  fold_kp_ = read_double("fold_kp", 15.0);
  fold_max_vel_ = read_double("fold_max_vel", 1.5);
  const double pub_hz = read_double("joint_state_publish_frequency", 100.0);
  joint_state_period_ = pub_hz > 0.0 ? 1.0 / pub_hz : 0.01;

  root_link_ = model_->GetLink(root_link_name);
  if (!root_link_) {
    root_link_ = model_->GetLink("gimbal_yaw");
  }
  if (!root_link_ && !model_->GetLinks().empty()) {
    root_link_ = model_->GetLinks().front();
  }
  if (!root_link_) {
    gzerr << "[GazeboRosSentryDrive] No root link found\n";
    return;
  }
  chassis_link_ = model_->GetLink("chassis");

  yaw_joint_ = model_->GetJoint(yaw_joint_name_);
  if (!yaw_joint_) {
    gzerr << "[GazeboRosSentryDrive] Joint not found: " << yaw_joint_name_ << "\n";
    return;
  }
  yaw_joint_->SetParam("fmax", 0, 150.0);

  for (size_t i = 0; i < fold_joint_names_.size(); ++i) {
    fold_joints_[i] = model_->GetJoint(fold_joint_names_[i]);
    if (!fold_joints_[i]) {
      gzerr << "[GazeboRosSentryDrive] Fold joint not found: " << fold_joint_names_[i] << "\n";
      return;
    }
    fold_joints_[i]->SetPosition(0, unfold_pos_[i]);
    fold_joints_[i]->SetParam("fmax", 0, 300.0);
  }

  for (size_t i = 0; i < wheel_joint_names_.size(); ++i) {
    wheel_joints_[i] = model_->GetJoint(wheel_joint_names_[i]);
    if (wheel_joints_[i]) {
      wheel_joints_[i]->SetParam("fmax", 0, 9.0);
    }
  }

  cmd_vel_sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
    cmd_topic, rclcpp::QoS(10),
    std::bind(&GazeboRosSentryDrive::OnCmdVel, this, std::placeholders::_1));
  fold_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
    fold_topic, rclcpp::QoS(10),
    std::bind(&GazeboRosSentryDrive::OnFoldCmd, this, std::placeholders::_1));
  joint_state_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(
    js_topic, rclcpp::QoS(10));

  last_update_time_ = model_->GetWorld()->SimTime();
  last_joint_state_time_ = last_update_time_;
  initialized_ = true;

  update_connection_ = event::Events::ConnectWorldUpdateBegin(
    std::bind(&GazeboRosSentryDrive::OnUpdate, this));

  RCLCPP_INFO(
    node_->get_logger(),
    "GazeboRosSentryDrive ready: root=%s cmd=%s fold=%s joint_states=%s (%.1f Hz)",
    root_link_->GetName().c_str(), cmd_topic.c_str(), fold_topic.c_str(),
    js_topic.c_str(), pub_hz);
}

void GazeboRosSentryDrive::OnCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->linear.y) ||
    !std::isfinite(msg->angular.z) || !std::isfinite(msg->angular.y) ||
    !std::isfinite(msg->angular.x))
  {
    return;
  }
  std::lock_guard<std::mutex> lock(cmd_mutex_);
  cmd_vx_ = std::clamp(msg->linear.x, -max_lin_vel_, max_lin_vel_);
  cmd_vy_ = std::clamp(msg->linear.y, -max_lin_vel_, max_lin_vel_);
  cmd_wz_ = std::clamp(msg->angular.z, -max_ang_vel_, max_ang_vel_);
  cmd_yaw_vel_ = msg->angular.y;
  if (std::abs(msg->angular.x) > 0.5) {
    home_requested_ = true;
  }
  new_cmd_ = true;
}

void GazeboRosSentryDrive::OnFoldCmd(const std_msgs::msg::Bool::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(cmd_mutex_);
  fold_enabled_ = msg->data;
}

void GazeboRosSentryDrive::OnUpdate()
{
  if (!initialized_ || !model_) {
    return;
  }

  const common::Time sim_time = model_->GetWorld()->SimTime();
  const double now = sim_time.Double();
  const double dt = (sim_time - last_update_time_).Double();
  last_update_time_ = sim_time;
  if (dt <= 0.0 || dt > 0.5) {
    return;
  }

  double vx_des, vy_des, wz_des, yaw_vel_cmd;
  bool home_req, fold;
  {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    if (new_cmd_) {
      last_cmd_sim_time_ = now;
      new_cmd_ = false;
    }
    vx_des = cmd_vx_;
    vy_des = cmd_vy_;
    wz_des = cmd_wz_;
    yaw_vel_cmd = cmd_yaw_vel_;
    home_req = home_requested_;
    home_requested_ = false;
    fold = fold_enabled_;
  }

  if (cmd_timeout_ > 0.0 && (now - last_cmd_sim_time_) > cmd_timeout_) {
    vx_des = 0.0;
    vy_des = 0.0;
    wz_des = 0.0;
    yaw_vel_cmd = 0.0;
  }

  // 1. Smooth acceleration limits for planar chassis velocity in gimbal_yaw frame
  const double max_dv = max_lin_acc_ * dt;
  const double max_dw = max_ang_acc_ * dt;
  vx_state_ += std::clamp(vx_des - vx_state_, -max_dv, max_dv);
  vy_state_ += std::clamp(vy_des - vy_state_, -max_dv, max_dv);
  wz_state_ += std::clamp(wz_des - wz_state_, -max_dw, max_dw);

  const bool commanding_motion =
    std::abs(vx_state_) > 1e-4 || std::abs(vy_state_) > 1e-4 || std::abs(wz_state_) > 1e-4 ||
    std::abs(vx_des) > 1e-4 || std::abs(vy_des) > 1e-4 || std::abs(wz_des) > 1e-4;

  // Only enforce planar body twist when actively moving/braking; when stationary let the
  // locked wheels and ground contact hold the robot smoothly without fighting ODE contacts.
  if (commanding_motion) {
    const auto pose = root_link_->WorldPose();
    const auto world_v_cmd = pose.Rot().RotateVector(
      ignition::math::Vector3d(vx_state_, vy_state_, 0.0));
    const auto cur_lin = root_link_->WorldLinearVel();
    const auto cur_ang = root_link_->WorldAngularVel();

    root_link_->SetLinearVel(
      ignition::math::Vector3d(world_v_cmd.X(), world_v_cmd.Y(), cur_lin.Z()));
    root_link_->SetAngularVel(
      ignition::math::Vector3d(cur_ang.X(), cur_ang.Y(), wz_state_));

    if (chassis_link_ && chassis_link_ != root_link_) {
      const auto ch_lin = chassis_link_->WorldLinearVel();
      const auto ch_ang = chassis_link_->WorldAngularVel();
      chassis_link_->SetLinearVel(
        ignition::math::Vector3d(world_v_cmd.X(), world_v_cmd.Y(), ch_lin.Z()));
      chassis_link_->SetAngularVel(
        ignition::math::Vector3d(ch_ang.X(), ch_ang.Y(), wz_state_));
    }
  }

  // 2. Big yaw (chassis_joint) velocity / homing / hold
  const double q0 = yaw_joint_->Position(0);
  if (home_req) {
    homing_ = true;
    have_hold_target_ = false;
  } else if (std::abs(yaw_vel_cmd) > 1e-4) {
    homing_ = false;
    have_hold_target_ = false;
  }

  double v0_des = 0.0;
  if (homing_) {
    const double err = std::atan2(std::sin(-q0), std::cos(-q0));
    v0_des = std::clamp(yaw_kp_ * err, -yaw_max_vel_, yaw_max_vel_);
    if (std::abs(err) < 0.005 && std::abs(yaw_vel_state_) < 0.05) {
      homing_ = false;
      yaw_hold_target_ = q0 + err;
      have_hold_target_ = true;
      v0_des = 0.0;
    }
  } else if (std::abs(yaw_vel_cmd) > 1e-4) {
    v0_des = std::clamp(yaw_vel_cmd, -yaw_max_vel_, yaw_max_vel_);
  } else {
    if (!have_hold_target_) {
      if (std::abs(yaw_vel_state_) < 0.05) {
        yaw_hold_target_ = q0;
        have_hold_target_ = true;
      }
      v0_des = 0.0;
    } else {
      v0_des = std::clamp(yaw_kp_ * (yaw_hold_target_ - q0), -yaw_max_vel_, yaw_max_vel_);
    }
  }

  const double max_dyaw = yaw_max_acc_ * dt;
  yaw_vel_state_ += std::clamp(v0_des - yaw_vel_state_, -max_dyaw, max_dyaw);
  yaw_joint_->SetParam("vel", 0, yaw_vel_state_);

  // 3. Spin the 4 omni wheels kinematically for visual fidelity
  const double c = std::cos(q0);
  const double s = std::sin(q0);
  const double vx_c = c * vx_state_ - s * vy_state_;
  const double vy_c = s * vx_state_ + c * vy_state_;
  const double inv_r = 1.0 / std::max(1e-4, wheel_radius_);
  constexpr double kInvSqrt2 = 0.7071067811865475;
  const std::array<double, 4> wheel_w = {
    (-kInvSqrt2 * vx_c - kInvSqrt2 * vy_c + wheel_arm_ * wz_state_) * inv_r,
    (-kInvSqrt2 * vx_c + kInvSqrt2 * vy_c + wheel_arm_ * wz_state_) * inv_r,
    ( kInvSqrt2 * vx_c + kInvSqrt2 * vy_c + wheel_arm_ * wz_state_) * inv_r,
    ( kInvSqrt2 * vx_c - kInvSqrt2 * vy_c + wheel_arm_ * wz_state_) * inv_r,
  };
  for (size_t i = 0; i < wheel_joints_.size(); ++i) {
    if (wheel_joints_[i]) {
      wheel_joints_[i]->SetParam("vel", 0, wheel_w[i]);
    }
  }

  // 4. Four-bar head retraction linkage (1_joint, 2_joint, 3_joint)
  const auto & target_fold = fold ? fold_pos_ : unfold_pos_;
  for (size_t i = 0; i < fold_joints_.size(); ++i) {
    const double q = fold_joints_[i]->Position(0);
    const double err = target_fold[i] - q;
    const double v = std::clamp(fold_kp_ * err, -fold_max_vel_, fold_max_vel_);
    fold_joints_[i]->SetParam("vel", 0, v);
  }

  // 5. Publish /joint_states at configured rate
  if ((sim_time - last_joint_state_time_).Double() + 1e-9 >= joint_state_period_) {
    PublishJointStates(sim_time);
    last_joint_state_time_ = sim_time;
  }
}

void GazeboRosSentryDrive::PublishJointStates(const common::Time & sim_time)
{
  sensor_msgs::msg::JointState js;
  js.header.stamp = rclcpp::Time(sim_time.sec, sim_time.nsec, RCL_ROS_TIME);

  js.name.reserve(8);
  js.position.reserve(8);
  js.velocity.reserve(8);

  js.name.push_back(yaw_joint_name_);
  js.position.push_back(yaw_joint_->Position(0));
  js.velocity.push_back(yaw_joint_->GetVelocity(0));

  for (size_t i = 0; i < fold_joints_.size(); ++i) {
    js.name.push_back(fold_joint_names_[i]);
    js.position.push_back(fold_joints_[i]->Position(0));
    js.velocity.push_back(fold_joints_[i]->GetVelocity(0));
  }

  for (size_t i = 0; i < wheel_joints_.size(); ++i) {
    if (wheel_joints_[i]) {
      js.name.push_back(wheel_joint_names_[i]);
      js.position.push_back(wheel_joints_[i]->Position(0));
      js.velocity.push_back(wheel_joints_[i]->GetVelocity(0));
    }
  }

  joint_state_pub_->publish(js);
}

}  // namespace gazebo
