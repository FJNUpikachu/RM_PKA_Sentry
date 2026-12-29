#ifndef MBOT_GAZEBO_PLUGINS__GAZEBO_ROS_SENTRY_DRIVE_HPP_
#define MBOT_GAZEBO_PLUGINS__GAZEBO_ROS_SENTRY_DRIVE_HPP_

#include <array>
#include <mutex>
#include <string>
#include <vector>

#include <gazebo/common/Plugin.hh>
#include <gazebo/common/Time.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>

namespace gazebo
{

class GazeboRosSentryDrive : public ModelPlugin
{
public:
  GazeboRosSentryDrive() = default;
  ~GazeboRosSentryDrive() override = default;

  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override;

private:
  void OnCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg);
  void OnFoldCmd(const std_msgs::msg::Bool::SharedPtr msg);
  void OnUpdate();
  void PublishJointStates(const common::Time & sim_time);

  physics::ModelPtr model_;
  physics::LinkPtr root_link_;
  physics::LinkPtr chassis_link_;
  physics::JointPtr yaw_joint_;
  std::array<physics::JointPtr, 3> fold_joints_{};
  std::array<physics::JointPtr, 4> wheel_joints_{};
  std::array<std::string, 3> fold_joint_names_{"1_joint", "2_joint", "3_joint"};
  std::array<std::string, 4> wheel_joint_names_{"L1_JOINT", "L2_JOINT", "L3_JOINT", "L4_JOINT"};
  std::string yaw_joint_name_{"chassis_joint"};

  std::array<double, 3> unfold_pos_{1.0, 0.0, -1.0};
  std::array<double, 3> fold_pos_{0.0, 0.0, 0.0};

  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr fold_sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  event::ConnectionPtr update_connection_;

  std::mutex cmd_mutex_;
  double cmd_vx_{0.0};
  double cmd_vy_{0.0};
  double cmd_wz_{0.0};
  double cmd_yaw_vel_{0.0};
  bool home_requested_{false};
  bool fold_enabled_{false};
  bool new_cmd_{false};
  double last_cmd_sim_time_{-1e9};

  // Filtered state
  double vx_state_{0.0};
  double vy_state_{0.0};
  double wz_state_{0.0};
  double yaw_vel_state_{0.0};
  bool homing_{false};
  bool have_hold_target_{false};
  double yaw_hold_target_{0.0};

  // Parameters
  double max_lin_vel_{3.5};
  double max_ang_vel_{10.0};
  double max_lin_acc_{6.0};
  double max_ang_acc_{12.0};
  double cmd_timeout_{0.5};
  double wheel_radius_{0.076};
  double wheel_arm_{0.2615};
  double yaw_kp_{8.0};
  double yaw_max_vel_{4.0};
  double yaw_max_acc_{12.0};
  double fold_kp_{15.0};
  double fold_max_vel_{1.5};
  double joint_state_period_{0.01};

  common::Time last_update_time_;
  common::Time last_joint_state_time_;
  bool initialized_{false};
};

}  // namespace gazebo

#endif  // MBOT_GAZEBO_PLUGINS__GAZEBO_ROS_SENTRY_DRIVE_HPP_
