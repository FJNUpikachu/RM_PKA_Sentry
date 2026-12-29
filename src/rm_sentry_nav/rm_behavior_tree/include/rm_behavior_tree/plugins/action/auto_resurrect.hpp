#ifndef RM_BEHAVIOR_TREE__PLUGINS__ACTION__AUTO_RESURRECT_HPP_
#define RM_BEHAVIOR_TREE__PLUGINS__ACTION__AUTO_RESURRECT_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "behaviortree_ros2/ros_node_params.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rm_interfaces/msg/game_progress.hpp"
#include "rm_interfaces/msg/outpost_hp.hpp"
#include "rm_interfaces/msg/sentry_cmd.hpp"
#include "rm_interfaces/msg/sentry_info.hpp"

namespace rm_behavior_tree
{

class AutoResurrect : public BT::StatefulActionNode
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using ActionClient = rclcpp_action::Client<NavigateToPose>;

  AutoResurrect(
    const std::string & name, const BT::NodeConfig & conf, const BT::RosNodeParams & params);

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<rm_interfaces::msg::SentryInfo>(
        "sentry_info", "0x020D sentry autonomous decision info"),
      BT::InputPort<rm_interfaces::msg::GameProgress>(
        "game_progress", "0x0001 current game progress (4 = in match)"),
      BT::InputPort<rm_interfaces::msg::OutpostHP>(
        "outpost_hp", "Friendly outpost HP (optional, 0 = destroyed)"),
      BT::InputPort<std::string>("cmd_topic", "sentry_cmd", "Topic for 0x0120 SentryCmd"),
      BT::InputPort<std::string>(
        "cmd_vel_topic", "cmd_vel", "Topic for zero cmd_vel while suspended"),
      BT::InputPort<std::string>(
        "nav_action_name", "navigate_to_pose", "Nav2 action server name to cancel upon death"),
      BT::InputPort<bool>(
        "publish_zero_cmd_vel", true, "Publish zero Twist while dead to hold chassis stationary"),
      BT::InputPort<bool>(
        "enable_instant_resurrect", true, "Allow gold-paid instant resurrection when urgent"),
      BT::InputPort<bool>(
        "force_instant_resurrect", false,
        "Buy instant resurrection unconditionally whenever affordable"),
      BT::InputPort<int>(
        "min_gold_reserve", 0, "Minimum gold reserve to keep after instant resurrection"),
      BT::InputPort<int>(
        "max_instant_resurrect_cost", 1000,
        "Maximum coin cost allowed for a single instant resurrection"),
      BT::InputPort<int>(
        "instant_revive_remain_time_sec", 120,
        "Buy instant resurrection when stage_remain_time <= this threshold (s)"),
      BT::InputPort<bool>(
        "revive_when_outpost_down", true,
        "Buy instant resurrection immediately when friendly outpost is destroyed"),
      BT::InputPort<int>(
        "base_crisis_hp", 5000,
        "Buy instant resurrection immediately when friendly base HP < this value"),
      BT::InputPort<double>(
        "cmd_publish_rate_hz", 2.0, "Periodic publish rate (Hz) while requesting resurrection"),
      BT::OutputPort<rm_interfaces::msg::SentryCmd>(
        "sentry_cmd_out", "Latest 0x0120 SentryCmd written to blackboard"),
      BT::OutputPort<int>(
        "revive_count",
        "Monotonic counter incremented each time sentry revives from death during a match"),
    };
  }

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

  static uint32_t packRawSentryCmd(const rm_interfaces::msg::SentryCmd & cmd);

private:
  enum class DecisionMode
  {
    OUTSIDE_MATCH,
    WAIT_COUNTDOWN,
    FREE_RESURRECT,
    INSTANT_RESURRECT,
  };

  static const char * decisionModeToString(DecisionMode mode);

  bool ensureRosInterfaces();
  void cancelAllNavGoals();
  void publishZeroVelocity();
  void stepResurrectLogic();

  std::weak_ptr<rclcpp::Node> node_;
  std::string current_cmd_topic_;
  std::string current_cmd_vel_topic_;
  std::string current_nav_action_name_;

  rclcpp::Publisher<rm_interfaces::msg::SentryCmd>::SharedPtr cmd_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;

  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor callback_executor_;
  ActionClient::SharedPtr nav_client_;

  DecisionMode last_decision_ = DecisionMode::WAIT_COUNTDOWN;
  bool has_published_cmd_ = false;
  bool died_in_match_ = false;
  int revive_count_ = 0;
  rm_interfaces::msg::SentryCmd last_sent_cmd_;

  std::chrono::steady_clock::time_point death_start_time_{};
  std::chrono::steady_clock::time_point last_cmd_pub_time_{};
  std::chrono::steady_clock::time_point last_zero_vel_time_{};
};

}  // namespace rm_behavior_tree

#endif  // RM_BEHAVIOR_TREE__PLUGINS__ACTION__AUTO_RESURRECT_HPP_
