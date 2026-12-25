#ifndef RM_BEHAVIOR_TREE__PLUGINS__ACTION__HOLD_POSITION_HPP_
#define RM_BEHAVIOR_TREE__PLUGINS__ACTION__HOLD_POSITION_HPP_

#include <memory>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "behaviortree_ros2/ros_node_params.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace rm_behavior_tree
{

class HoldPosition : public BT::StatefulActionNode
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using NavClient = rclcpp_action::Client<NavigateToPose>;

  HoldPosition(
    const std::string & name, const BT::NodeConfig & conf, const BT::RosNodeParams & params);

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>(
        "nav_action_name", "navigate_to_pose", "Nav2 NavigateToPose action name"),
      BT::InputPort<std::string>(
        "cmd_vel_topic", "cmd_vel", "Chassis velocity topic for initial stop frame"),
      BT::InputPort<bool>(
        "cancel_nav_on_enter", true,
        "Cancel any active/in-flight Nav2 goals once upon entering standby"),
      BT::InputPort<bool>(
        "publish_zero_vel_on_enter", true,
        "Publish one zero Twist frame upon entering standby"),
    };
  }

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  bool ensureRosInterfaces();
  void cancelActiveNavGoals();
  void publishZeroVelocity();

  std::weak_ptr<rclcpp::Node> node_;
  std::string current_nav_action_name_;
  std::string current_cmd_vel_topic_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor callback_executor_;
  NavClient::SharedPtr nav_client_;
};

}  // namespace rm_behavior_tree

#endif  // RM_BEHAVIOR_TREE__PLUGINS__ACTION__HOLD_POSITION_HPP_
