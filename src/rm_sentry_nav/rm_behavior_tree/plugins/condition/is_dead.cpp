#include "rm_behavior_tree/plugins/condition/is_dead.hpp"

namespace rm_behavior_tree
{

IsDeadCondition::IsDeadCondition(const std::string & name, const BT::NodeConfig & config)
: BT::SimpleConditionNode(name, std::bind(&IsDeadCondition::checkIsDead, this), config)
{
}

BT::NodeStatus IsDeadCondition::checkIsDead()
{
  auto msg = getInput<rm_interfaces::msg::CurrentHP>("message");
  if (!msg) {
    return BT::NodeStatus::FAILURE;
  }

  int dead_hp_threshold = 0;
  getInput("dead_hp_threshold", dead_hp_threshold);

  return (static_cast<int>(msg->current_hp) <= dead_hp_threshold)
           ? BT::NodeStatus::SUCCESS
           : BT::NodeStatus::FAILURE;
}

}  // namespace rm_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<rm_behavior_tree::IsDeadCondition>("IsDead");
}
