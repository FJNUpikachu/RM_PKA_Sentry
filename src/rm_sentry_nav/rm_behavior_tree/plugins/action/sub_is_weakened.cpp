#include "rm_behavior_tree/plugins/action/sub_is_weakened.hpp"

namespace rm_behavior_tree
{

SubIsWeakenedAction::SubIsWeakenedAction(
  const std::string & name, const BT::NodeConfig & conf, const BT::RosNodeParams & params)
: BT::RosTopicSubNode<std_msgs::msg::Bool>(name, conf, params)
{
}

BT::NodeStatus SubIsWeakenedAction::onTick(const std::shared_ptr<std_msgs::msg::Bool> & last_msg)
{
  if (last_msg) {
    initialized_default_ = true;
    setOutput("is_weakened", last_msg->data);
    return BT::NodeStatus::SUCCESS;
  }

  if (!initialized_default_) {
    setOutput("is_weakened", false);
    initialized_default_ = true;
  }

  return BT::NodeStatus::SUCCESS;
}

}  // namespace rm_behavior_tree

#include "behaviortree_ros2/plugins.hpp"
CreateRosNodePlugin(rm_behavior_tree::SubIsWeakenedAction, "SubIsWeakened");
