#include "rm_behavior_tree/plugins/action/sub_sentry_info.hpp"

namespace rm_behavior_tree
{

SubSentryInfoAction::SubSentryInfoAction(
  const std::string & name, const BT::NodeConfig & conf, const BT::RosNodeParams & params)
: BT::RosTopicSubNode<rm_interfaces::msg::SentryInfo>(name, conf, params)
{
}

BT::NodeStatus SubSentryInfoAction::onTick(
  const std::shared_ptr<rm_interfaces::msg::SentryInfo> & last_msg)
{
  if (last_msg) {
    initialized_default_ = true;
    setOutput("sentry_info", *last_msg);
    return BT::NodeStatus::SUCCESS;
  }

  if (!initialized_default_) {
    rm_interfaces::msg::SentryInfo default_info;
    default_info.can_free_resurrect = false;
    default_info.can_instant_resurrect = false;
    default_info.instant_resurrect_cost = 0;
    default_info.is_out_of_combat = true;
    default_info.current_posture = 3;
    default_info.stage_remain_time = 420;
    default_info.base_hp = 5000;
    setOutput("sentry_info", default_info);
    initialized_default_ = true;
  }

  return BT::NodeStatus::SUCCESS;
}

}  // namespace rm_behavior_tree

#include "behaviortree_ros2/plugins.hpp"
CreateRosNodePlugin(rm_behavior_tree::SubSentryInfoAction, "SubSentryInfo");
