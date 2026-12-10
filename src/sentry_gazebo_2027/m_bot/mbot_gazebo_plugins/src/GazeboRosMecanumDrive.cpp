#include <mbot_gazebo_plugins/GazeboRosMecanumDrive.hpp>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Time.hh>
#include <gazebo/util/system.hh>

#include <algorithm>
#include <cmath>
#include <functional>

namespace gazebo
{
GZ_REGISTER_MODEL_PLUGIN(GazeboRosMecanumDrive)

GazeboRosMecanumDrive::GazeboRosMecanumDrive()
: last_command_time_(std::chrono::steady_clock::now())
{
}

void GazeboRosMecanumDrive::Load(physics::ModelPtr model, sdf::ElementPtr sdf)
{
  model_ = model;
  node_ = gazebo_ros::Node::Get(sdf);
  if (!node_) {
    gzerr << "Unable to create the ROS 2 node for GazeboRosMecanumDrive\n";
    return;
  }

  auto read_string = [&sdf](const std::string & name, const std::string & fallback) {
      return sdf->HasElement(name) ? sdf->Get<std::string>(name) : fallback;
    };
  auto read_double = [&sdf](const std::string & name, double fallback) {
      return sdf->HasElement(name) ? sdf->Get<double>(name) : fallback;
    };
  auto read_bool = [&sdf](const std::string & name, bool fallback) {
      return sdf->HasElement(name) ? sdf->Get<bool>(name) : fallback;
    };
  auto joint_name = [&sdf](const std::string & name, const std::string & fallback) {
      return sdf->HasElement(name) ? sdf->Get<std::string>(name) : fallback;
    };

  const std::array<std::string, 4> names = {
    joint_name("front_left_joint", "front_left_mecanum_wheel_joint"),
    joint_name("front_right_joint", "front_right_mecanum_wheel_joint"),
    joint_name("rear_left_joint", "rear_left_mecanum_wheel_joint"),
    joint_name("rear_right_joint", "rear_right_mecanum_wheel_joint")};
  for (size_t i = 0; i < names.size(); ++i) {
    wheel_joints_[i] = model_->GetJoint(names[i]);
    if (!wheel_joints_[i]) {
      gzerr << "Mecanum wheel joint not found: " << names[i] << "\n";
      return;
    }
  }

  wheel_radius_ = read_double("wheel_radius", wheel_radius_);
  wheel_base_ = read_double("wheel_base", wheel_base_);
  wheel_track_ = read_double("wheel_track", wheel_track_);
  max_wheel_torque_ = read_double("max_wheel_torque", max_wheel_torque_);
  odometry_rate_ = std::max(1.0, read_double("odometry_rate", odometry_rate_));
  odometry_frame_ = read_string("odometry_frame", odometry_frame_);
  robot_base_frame_ = read_string("robot_base_frame", robot_base_frame_);
  publish_tf_ = read_bool("publish_odom_tf", publish_tf_);

  for (const auto & joint : wheel_joints_) {
    joint->SetParam("fmax", 0, max_wheel_torque_);
  }

  cmd_vel_subscriber_ = node_->create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel", rclcpp::QoS(10),
    std::bind(&GazeboRosMecanumDrive::OnCmdVel, this, std::placeholders::_1));
  odometry_publisher_ = node_->create_publisher<nav_msgs::msg::Odometry>("odom", 10);
  if (publish_tf_) {
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*node_);
  }

  last_odometry_time_ = model_->GetWorld()->SimTime();
  update_connection_ = event::Events::ConnectWorldUpdateBegin(
    std::bind(&GazeboRosMecanumDrive::OnUpdate, this));

  RCLCPP_INFO(
    node_->get_logger(),
    "ROS 2 mecanum drive ready: four wheels, wheelbase %.3f m, track %.3f m",
    wheel_base_, wheel_track_);
}

void GazeboRosMecanumDrive::OnCmdVel(const geometry_msgs::msg::Twist::SharedPtr message)
{
  std::lock_guard<std::mutex> lock(command_mutex_);
  command_vx_ = message->linear.x;
  command_vy_ = message->linear.y;
  command_wz_ = message->angular.z;
  last_command_time_ = std::chrono::steady_clock::now();
}

void GazeboRosMecanumDrive::OnUpdate()
{
  if (!model_) {
    return;
  }

  double vx;
  double vy;
  double wz;
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    vx = command_vx_;
    vy = command_vy_;
    wz = command_wz_;
    if (std::chrono::duration<double>(std::chrono::steady_clock::now() - last_command_time_).count() > 0.5) {
      vx = 0.0;
      vy = 0.0;
      wz = 0.0;
    }
  }

  const double half_sum = 0.5 * (wheel_base_ + wheel_track_);
  const std::array<double, 4> wheel_speed = {
    (vx - vy - half_sum * wz) / wheel_radius_,
    (vx + vy + half_sum * wz) / wheel_radius_,
    (vx + vy - half_sum * wz) / wheel_radius_,
    (vx - vy + half_sum * wz) / wheel_radius_};
  for (size_t i = 0; i < wheel_joints_.size(); ++i) {
    wheel_joints_[i]->SetVelocity(0, wheel_speed[i]);
  }

  const auto pose = model_->WorldPose();
  const auto commanded_world_velocity = pose.Rot().RotateVector(
    ignition::math::Vector3d(vx, vy, 0.0));

  // The planar command is applied directly because the simulated mecanum
  // wheels do not model individual rollers. Do not zero the other degrees
  // of freedom here: doing so prevents gravity/contact resolution from
  // changing z, roll, or pitch when the robot drives over a slope.
  const auto current_world_linear_velocity = model_->WorldLinearVel();
  const auto current_world_angular_velocity = model_->WorldAngularVel();
  model_->SetWorldTwist(
    ignition::math::Vector3d(
      commanded_world_velocity.X(), commanded_world_velocity.Y(),
      current_world_linear_velocity.Z()),
    ignition::math::Vector3d(
      current_world_angular_velocity.X(), current_world_angular_velocity.Y(), wz),
    true);

  const auto simulation_time = model_->GetWorld()->SimTime();
  const double publish_period = 1.0 / odometry_rate_;
  if ((simulation_time - last_odometry_time_).Double() >= publish_period) {
    PublishOdometry(simulation_time, model_->WorldPose());
    last_odometry_time_ = simulation_time;
  }
}

void GazeboRosMecanumDrive::PublishOdometry(
  const common::Time & simulation_time, const ignition::math::Pose3d & pose)
{
  const rclcpp::Time stamp(simulation_time.sec, simulation_time.nsec, RCL_ROS_TIME);
  nav_msgs::msg::Odometry odometry;
  odometry.header.stamp = stamp;
  odometry.header.frame_id = odometry_frame_;
  odometry.child_frame_id = robot_base_frame_;
  odometry.pose.pose.position.x = pose.Pos().X();
  odometry.pose.pose.position.y = pose.Pos().Y();
  odometry.pose.pose.position.z = pose.Pos().Z();
  odometry.pose.pose.orientation.x = pose.Rot().X();
  odometry.pose.pose.orientation.y = pose.Rot().Y();
  odometry.pose.pose.orientation.z = pose.Rot().Z();
  odometry.pose.pose.orientation.w = pose.Rot().W();

  // Report the motion resolved by Gazebo, including vertical motion and
  // pitch/roll rates on slopes, instead of echoing the commanded planar
  // velocity.
  const auto body_linear_velocity = pose.Rot().Inverse().RotateVector(
    model_->WorldLinearVel());
  const auto body_angular_velocity = pose.Rot().Inverse().RotateVector(
    model_->WorldAngularVel());
  odometry.twist.twist.linear.x = body_linear_velocity.X();
  odometry.twist.twist.linear.y = body_linear_velocity.Y();
  odometry.twist.twist.linear.z = body_linear_velocity.Z();
  odometry.twist.twist.angular.x = body_angular_velocity.X();
  odometry.twist.twist.angular.y = body_angular_velocity.Y();
  odometry.twist.twist.angular.z = body_angular_velocity.Z();
  odometry_publisher_->publish(odometry);

  if (tf_broadcaster_) {
    geometry_msgs::msg::TransformStamped transform;
    transform.header = odometry.header;
    transform.child_frame_id = robot_base_frame_;
    transform.transform.translation.x = pose.Pos().X();
    transform.transform.translation.y = pose.Pos().Y();
    transform.transform.translation.z = pose.Pos().Z();
    transform.transform.rotation = odometry.pose.pose.orientation;
    tf_broadcaster_->sendTransform(transform);
  }
}

}  // namespace gazebo
