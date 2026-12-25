#include "rm_behavior_tree/plugins/action/hold_position.hpp"

#include <chrono>

namespace rm_behavior_tree
{

HoldPosition::HoldPosition(
  const std::string & name, const BT::NodeConfig & conf, const BT::RosNodeParams & params)
: BT::StatefulActionNode(name, conf), node_(params.nh)
{
  ensureRosInterfaces();
}

bool HoldPosition::ensureRosInterfaces()
{
  auto node = node_.lock();
  if (!node) {
    return false;
  }

  std::string cmd_vel_topic = "cmd_vel";
  getInput("cmd_vel_topic", cmd_vel_topic);
  if (cmd_vel_topic.empty()) {
    cmd_vel_topic = "cmd_vel";
  }
  if (!cmd_vel_pub_ || current_cmd_vel_topic_ != cmd_vel_topic) {
    cmd_vel_pub_ = node->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic, 10);
    current_cmd_vel_topic_ = cmd_vel_topic;
  }

  std::string nav_action_name = "navigate_to_pose";
  getInput("nav_action_name", nav_action_name);
  if (nav_action_name.empty()) {
    nav_action_name = "navigate_to_pose";
  }
  if (!nav_client_ || current_nav_action_name_ != nav_action_name) {
    if (!callback_group_) {
      callback_group_ =
        node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
      callback_executor_.add_callback_group(callback_group_, node->get_node_base_interface());
    }
    nav_client_ =
      rclcpp_action::create_client<NavigateToPose>(node, nav_action_name, callback_group_);
    current_nav_action_name_ = nav_action_name;
  }

  return true;
}

void HoldPosition::cancelActiveNavGoals()
{
  auto node = node_.lock();
  if (!node || !nav_client_) {
    return;
  }

  if (!nav_client_->action_server_is_ready()) {
    if (!nav_client_->wait_for_action_server(std::chrono::milliseconds(20))) {
      return;
    }
  }

  try {
    auto future_cancel = nav_client_->async_cancel_all_goals();
    callback_executor_.spin_until_future_complete(
      future_cancel, std::chrono::milliseconds(50));
  } catch (const std::exception & e) {
    RCLCPP_WARN(
      node->get_logger(), "HoldPosition: async_cancel_all_goals exception ignored: %s", e.what());
  }
}

void HoldPosition::publishZeroVelocity()
{
  if (cmd_vel_pub_) {
    geometry_msgs::msg::Twist zero_twist;
    cmd_vel_pub_->publish(zero_twist);
  }
}

BT::NodeStatus HoldPosition::onStart()
{
  if (!rclcpp::ok() || !ensureRosInterfaces()) {
    return BT::NodeStatus::FAILURE;
  }

  bool cancel_nav_on_enter = true;
  bool publish_zero_vel_on_enter = true;
  getInput("cancel_nav_on_enter", cancel_nav_on_enter);
  getInput("publish_zero_vel_on_enter", publish_zero_vel_on_enter);

  if (cancel_nav_on_enter) {
    cancelActiveNavGoals();
  }
  if (publish_zero_vel_on_enter) {
    publishZeroVelocity();
  }

  if (auto node = node_.lock()) {
    RCLCPP_INFO(
      node->get_logger(),
      "HoldPosition: no target in range -> holding current position on standby.");
  }
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus HoldPosition::onRunning()
{
  if (!rclcpp::ok() || !ensureRosInterfaces()) {
    return BT::NodeStatus::FAILURE;
  }
  callback_executor_.spin_some();
  return BT::NodeStatus::RUNNING;
}

void HoldPosition::onHalted()
{
  // Do not cancel Nav2 goals on halt so newly dispatched pursuit/retreat goals are untouched.
}

}  // namespace rm_behavior_tree

#include "behaviortree_ros2/plugins.hpp"
CreateRosNodePlugin(rm_behavior_tree::HoldPosition, "HoldPosition");
