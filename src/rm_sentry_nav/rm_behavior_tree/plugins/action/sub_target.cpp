#include "rm_behavior_tree/plugins/action/sub_target.hpp"

namespace rm_behavior_tree
{

SubTargetAction::SubTargetAction(
  const std::string & name, const BT::NodeConfig & conf, const BT::RosNodeParams & params)
: BT::RosTopicSubNode<rm_interfaces::msg::Target>(name, conf, params)
{
}

BT::NodeStatus SubTargetAction::onTick(
  const std::shared_ptr<rm_interfaces::msg::Target> & last_msg)
{
  double timeout_sec = 1.0;
  getInput("timeout_sec", timeout_sec);

  const auto now = std::chrono::steady_clock::now();

  if (last_msg) {
    last_rx_time_ = now;
    has_received_ = true;
    timed_out_ = false;
    initialized_empty_ = true;
    setOutput("target", *last_msg);
    return BT::NodeStatus::SUCCESS;
  }

  if (!initialized_empty_) {
    rm_interfaces::msg::Target empty_target;
    empty_target.tracking = false;
    empty_target.id = "";
    setOutput("target", empty_target);
    initialized_empty_ = true;
    return BT::NodeStatus::SUCCESS;
  }

  if (has_received_ && !timed_out_ && timeout_sec > 0.0) {
    const double elapsed = std::chrono::duration<double>(now - last_rx_time_).count();
    if (elapsed > timeout_sec) {
      rm_interfaces::msg::Target cleared_target;
      cleared_target.tracking = false;
      cleared_target.id = "";
      setOutput("target", cleared_target);
      timed_out_ = true;
    }
  }

  return BT::NodeStatus::SUCCESS;
}

}  // namespace rm_behavior_tree

#include "behaviortree_ros2/plugins.hpp"
CreateRosNodePlugin(rm_behavior_tree::SubTargetAction, "SubTarget");
