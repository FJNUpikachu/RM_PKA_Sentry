#include "rm_behavior_tree/plugins/action/send_nav2_goal.hpp"

#include <cmath>

namespace rm_behavior_tree
{

SendNav2Goal::SendNav2Goal(
  const std::string & name, const BT::NodeConfig & conf, const BT::RosNodeParams & params)
: BT::ActionNodeBase(name, conf),
  node_(params.nh),
  default_action_name_(
    params.default_port_value.empty() ? "navigate_to_pose" : params.default_port_value)
{
  std::string action_name;
  if (!getInput("action_name", action_name) || action_name.empty()) {
    action_name = default_action_name_;
  }
  ensureClient(action_name);
}

bool SendNav2Goal::ensureClient(const std::string & action_name)
{
  if (action_client_ && current_action_name_ == action_name) {
    return true;
  }

  auto node = node_.lock();
  if (!node) {
    return false;
  }

  if (!callback_group_) {
    callback_group_ =
      node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    callback_executor_.add_callback_group(callback_group_, node->get_node_base_interface());
  }

  action_client_ =
    rclcpp_action::create_client<NavigateToPose>(node, action_name, callback_group_);
  current_action_name_ = action_name;
  return true;
}

bool SendNav2Goal::shouldUpdateGoal(
  const geometry_msgs::msg::PoseStamped & new_goal, double update_threshold,
  double min_update_interval) const
{
  if (!has_sent_goal_) {
    return true;
  }

  const auto now = std::chrono::steady_clock::now();
  const double elapsed = std::chrono::duration<double>(now - last_send_time_).count();
  if (elapsed < min_update_interval) {
    return false;
  }

  const double dx = new_goal.pose.position.x - last_sent_goal_.pose.position.x;
  const double dy = new_goal.pose.position.y - last_sent_goal_.pose.position.y;
  return std::hypot(dx, dy) >= update_threshold;
}

bool SendNav2Goal::dispatchGoal(const geometry_msgs::msg::PoseStamped & goal_pose)
{
  auto node = node_.lock();
  if (!node || !action_client_) {
    return false;
  }

  if (!action_client_->action_server_is_ready()) {
    if (!action_client_->wait_for_action_server(std::chrono::milliseconds(50))) {
      RCLCPP_WARN_THROTTLE(
        node->get_logger(), *node->get_clock(), 2000,
        "SendNav2Goal: action server '%s' is not ready yet.", current_action_name_.c_str());
      return false;
    }
  }

  const uint64_t seq = ++goal_seq_;
  pending_result_ = false;
  goal_rejected_ = false;
  last_result_code_ = rclcpp_action::ResultCode::UNKNOWN;

  NavigateToPose::Goal goal_msg;
  goal_msg.pose = goal_pose;
  if (goal_msg.pose.header.frame_id.empty()) {
    goal_msg.pose.header.frame_id = "map";
  }
  goal_msg.pose.header.stamp = node->now();

  ActionClient::SendGoalOptions options;
  options.goal_response_callback = [this, seq](const GoalHandle::SharedPtr & handle) {
    if (seq != goal_seq_) {
      return;
    }
    if (!handle) {
      goal_rejected_ = true;
      if (auto n = node_.lock()) {
        RCLCPP_WARN(n->get_logger(), "SendNav2Goal: goal rejected by Nav2.");
      }
      return;
    }
    active_goal_handle_ = handle;
  };

  options.result_callback = [this, seq](const GoalHandle::WrappedResult & result) {
    if (seq != goal_seq_) {
      return;
    }
    pending_result_ = true;
    last_result_code_ = result.code;
    active_goal_handle_.reset();
  };

  // Directly send new goal so Nav2 bt_navigator preempts smoothly without stopping
  action_client_->async_send_goal(goal_msg, options);

  last_sent_goal_ = goal_msg.pose;
  has_sent_goal_ = true;
  last_send_time_ = std::chrono::steady_clock::now();
  state_ = State::NAVIGATING;

  RCLCPP_INFO(
    node->get_logger(), "SendNav2Goal: dispatching pursuit goal [%.2f, %.2f] (seq=%lu)",
    goal_msg.pose.pose.position.x, goal_msg.pose.pose.position.y, seq);
  return true;
}

BT::NodeStatus SendNav2Goal::tick()
{
  if (!rclcpp::ok()) {
    halt();
    return BT::NodeStatus::FAILURE;
  }

  std::string action_name;
  if (!getInput("action_name", action_name) || action_name.empty()) {
    action_name = default_action_name_;
  }
  if (!ensureClient(action_name)) {
    return BT::NodeStatus::FAILURE;
  }

  auto goal_pose = getInput<geometry_msgs::msg::PoseStamped>("goal");
  if (!goal_pose) {
    if (auto node = node_.lock()) {
      RCLCPP_WARN_THROTTLE(
        node->get_logger(), *node->get_clock(), 2000,
        "SendNav2Goal: missing input port [goal]");
    }
    return BT::NodeStatus::FAILURE;
  }

  double update_threshold = 0.3;
  double min_update_interval = 0.25;
  bool hold_on_success = true;
  getInput("update_threshold", update_threshold);
  getInput("min_update_interval", min_update_interval);
  getInput("hold_on_success", hold_on_success);

  callback_executor_.spin_some();

  if (state_ == State::IDLE) {
    if (!dispatchGoal(goal_pose.value())) {
      return BT::NodeStatus::FAILURE;
    }
    setStatus(BT::NodeStatus::RUNNING);
    return BT::NodeStatus::RUNNING;
  }

  if (state_ == State::NAVIGATING) {
    if (goal_rejected_) {
      state_ = State::IDLE;
      has_sent_goal_ = false;
      goal_rejected_ = false;
      return BT::NodeStatus::FAILURE;
    }

    if (pending_result_) {
      pending_result_ = false;
      if (last_result_code_ == rclcpp_action::ResultCode::SUCCEEDED) {
        if (hold_on_success) {
          state_ = State::HOLDING;
        } else {
          state_ = State::IDLE;
          has_sent_goal_ = false;
          return BT::NodeStatus::SUCCESS;
        }
      } else {
        if (auto node = node_.lock()) {
          RCLCPP_WARN(
            node->get_logger(), "SendNav2Goal: navigation ended with code %d",
            static_cast<int>(last_result_code_));
        }
        state_ = State::IDLE;
        has_sent_goal_ = false;
        return BT::NodeStatus::FAILURE;
      }
    }

    if (
      state_ == State::NAVIGATING &&
      shouldUpdateGoal(goal_pose.value(), update_threshold, min_update_interval))
    {
      dispatchGoal(goal_pose.value());
    }
    return BT::NodeStatus::RUNNING;
  }

  // State::HOLDING — already at attack pose, re-dispatch only when target shifts significantly
  if (shouldUpdateGoal(goal_pose.value(), update_threshold, min_update_interval)) {
    dispatchGoal(goal_pose.value());
  }
  return BT::NodeStatus::RUNNING;
}

void SendNav2Goal::halt()
{
  ++goal_seq_;
  callback_executor_.spin_some();
  if (state_ == State::NAVIGATING && action_client_) {
    try {
      if (active_goal_handle_) {
        auto future_cancel = action_client_->async_cancel_goal(active_goal_handle_);
        callback_executor_.spin_until_future_complete(
          future_cancel, std::chrono::milliseconds(50));
      } else if (action_client_->action_server_is_ready()) {
        auto future_cancel_all = action_client_->async_cancel_all_goals();
        callback_executor_.spin_until_future_complete(
          future_cancel_all, std::chrono::milliseconds(50));
      }
    } catch (const std::exception & e) {
      if (auto node = node_.lock()) {
        RCLCPP_WARN(node->get_logger(), "SendNav2Goal: cancel exception ignored: %s", e.what());
      }
    }
  }

  active_goal_handle_.reset();
  state_ = State::IDLE;
  has_sent_goal_ = false;
  pending_result_ = false;
  goal_rejected_ = false;

  if (auto node = node_.lock()) {
    RCLCPP_INFO(node->get_logger(), "SendNav2Goal: halted and cleared active pursuit goal.");
  }
}

}  // namespace rm_behavior_tree

#include "behaviortree_ros2/plugins.hpp"
CreateRosNodePlugin(rm_behavior_tree::SendNav2Goal, "SendNav2Goal");
