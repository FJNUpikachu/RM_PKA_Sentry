#ifndef MBOT_GAZEBO_PLUGINS__GAZEBO_ROS_MECANUM_DRIVE_HPP_
#define MBOT_GAZEBO_PLUGINS__GAZEBO_ROS_MECANUM_DRIVE_HPP_

#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <array>
#include <chrono>
#include <mutex>
#include <string>

namespace gazebo
{

class GazeboRosMecanumDrive : public ModelPlugin
{
public:
  GazeboRosMecanumDrive();
  ~GazeboRosMecanumDrive() override = default;

  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override;

private:
  void OnUpdate();
  void OnCmdVel(const geometry_msgs::msg::Twist::SharedPtr message);
  void PublishOdometry(const common::Time & simulation_time,
                       const ignition::math::Pose3d & pose);

  physics::ModelPtr model_;
  std::array<physics::JointPtr, 4> wheel_joints_{};
  event::ConnectionPtr update_connection_;

  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_subscriber_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_publisher_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  std::string odometry_frame_{"odom"};
  std::string robot_base_frame_{"base_link"};
  double wheel_radius_{0.06};
  double wheel_base_{0.26};
  double wheel_track_{0.28};
  double max_wheel_torque_{20.0};
  double odometry_rate_{50.0};
  bool publish_tf_{true};

  std::mutex command_mutex_;
  double command_vx_{0.0};
  double command_vy_{0.0};
  double command_wz_{0.0};
  std::chrono::steady_clock::time_point last_command_time_;
  common::Time last_odometry_time_;
};

}  // namespace gazebo

#endif  // MBOT_GAZEBO_PLUGINS__GAZEBO_ROS_MECANUM_DRIVE_HPP_
