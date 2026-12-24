#ifndef RM_BEHAVIOR_TREE__PLUGINS__CONDITION__IS_DEAD_HPP_
#define RM_BEHAVIOR_TREE__PLUGINS__CONDITION__IS_DEAD_HPP_

#include "behaviortree_cpp/condition_node.h"
#include "rm_interfaces/msg/current_hp.hpp"

namespace rm_behavior_tree
{

class IsDeadCondition : public BT::SimpleConditionNode
{
public:
  IsDeadCondition(const std::string & name, const BT::NodeConfig & config);

  BT::NodeStatus checkIsDead();

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<rm_interfaces::msg::CurrentHP>("message", "Current HP message (0x0201)"),
      BT::InputPort<int>("dead_hp_threshold", 0, "HP <= threshold is considered dead"),
    };
  }
};

}  // namespace rm_behavior_tree

#endif  // RM_BEHAVIOR_TREE__PLUGINS__CONDITION__IS_DEAD_HPP_
