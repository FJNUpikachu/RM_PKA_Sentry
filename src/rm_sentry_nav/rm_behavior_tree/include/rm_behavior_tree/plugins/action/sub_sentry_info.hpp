#ifndef RM_BEHAVIOR_TREE__PLUGINS__ACTION__SUB_SENTRY_INFO_HPP_
#define RM_BEHAVIOR_TREE__PLUGINS__ACTION__SUB_SENTRY_INFO_HPP_

#include <memory>

#include "behaviortree_ros2/bt_topic_sub_node.hpp"
#include "rm_interfaces/msg/sentry_info.hpp"

namespace rm_behavior_tree
{

class SubSentryInfoAction : public BT::RosTopicSubNode<rm_interfaces::msg::SentryInfo>
{
public:
  SubSentryInfoAction(
    const std::string & name, const BT::NodeConfig & conf, const BT::RosNodeParams & params);

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({
      BT::OutputPort<rm_interfaces::msg::SentryInfo>(
        "sentry_info", "Latest 0x020D sentry autonomous decision info"),
    });
  }

  BT::NodeStatus onTick(
    const std::shared_ptr<rm_interfaces::msg::SentryInfo> & last_msg) override;

private:
  bool initialized_default_ = false;
};

}  // namespace rm_behavior_tree

#endif  // RM_BEHAVIOR_TREE__PLUGINS__ACTION__SUB_SENTRY_INFO_HPP_
