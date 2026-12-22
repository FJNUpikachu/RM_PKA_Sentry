#ifndef RM_BEHAVIOR_TREE__PLUGINS__ACTION__SEND_NAV2_GOAL_HPP_
#define RM_BEHAVIOR_TREE__PLUGINS__ACTION__SEND_NAV2_GOAL_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "behaviortree_ros2/ros_node_params.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace rm_behavior_tree
{

class SendNav2Goal : public BT::ActionNodeBase
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using ActionClient = rclcpp_action::Client<NavigateToPose>;
  using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  SendNav2Goal(
    const std::string & name, const BT::NodeConfig & conf, const BT::RosNodeParams & params);

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "Dynamic PoseStamped goal for Nav2"),
      BT::InputPort<std::string>("action_name", "navigate_to_pose", "Nav2 action server name"),
      BT::InputPort<double>(
        "update_threshold", 0.3,
        "Minimum goal translation delta (m) to trigger seamless preemption"),
      BT::InputPort<double>(
        "min_update_interval", 0.25, "Minimum interval (s) between preemptive goal updates"),
      BT::InputPort<bool>(
        "hold_on_success", true,
        "Stay RUNNING after reaching goal until goal shifts or node is halted"),
    };
  }

  BT::NodeStatus tick() override;
  void halt() override;

private:
  enum class State
  {
    IDLE,
    NAVIGATING,
    HOLDING,
  };

  bool ensureClient(const std::string & action_name);
  bool shouldUpdateGoal(
    const geometry_msgs::msg::PoseStamped & new_goal, double update_threshold,
    double min_update_interval) const;
  bool dispatchGoal(const geometry_msgs::msg::PoseStamped & goal_pose);

  std::weak_ptr<rclcpp::Node> node_;
  std::string default_action_name_;
  std::string current_action_name_;

  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor callback_executor_;
  ActionClient::SharedPtr action_client_;

  State state_ = State::IDLE;
  uint64_t goal_seq_ = 0;
  GoalHandle::SharedPtr active_goal_handle_;

  bool has_sent_goal_ = false;
  geometry_msgs::msg::PoseStamped last_sent_goal_;
  std::chrono::steady_clock::time_point last_send_time_{};

  bool pending_result_ = false;
  rclcpp_action::ResultCode last_result_code_ = rclcpp_action::ResultCode::UNKNOWN;
  bool goal_rejected_ = false;
};

}  // namespace rm_behavior_tree

#endif  // RM_BEHAVIOR_TREE__PLUGINS__ACTION__SEND_NAV2_GOAL_HPP_
