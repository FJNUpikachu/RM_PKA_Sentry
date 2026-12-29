#ifndef RM_BEHAVIOR_TREE__PLUGINS__ACTION__SUB_IS_WEAKENED_HPP_
#define RM_BEHAVIOR_TREE__PLUGINS__ACTION__SUB_IS_WEAKENED_HPP_

#include <memory>

#include "behaviortree_ros2/bt_topic_sub_node.hpp"
#include "std_msgs/msg/bool.hpp"

namespace rm_behavior_tree
{

class SubIsWeakenedAction : public BT::RosTopicSubNode<std_msgs::msg::Bool>
{
public:
  SubIsWeakenedAction(
    const std::string & name, const BT::NodeConfig & conf, const BT::RosNodeParams & params);

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({
      BT::OutputPort<bool>(
        "is_weakened", "Whether the sentry is currently in weakened state"),
    });
  }

  BT::NodeStatus onTick(const std::shared_ptr<std_msgs::msg::Bool> & last_msg) override;

private:
  bool initialized_default_ = false;
};

}  // namespace rm_behavior_tree

#endif  // RM_BEHAVIOR_TREE__PLUGINS__ACTION__SUB_IS_WEAKENED_HPP_
