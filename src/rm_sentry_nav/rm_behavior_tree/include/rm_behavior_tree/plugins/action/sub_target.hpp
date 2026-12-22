#ifndef RM_BEHAVIOR_TREE__PLUGINS__ACTION__SUB_TARGET_HPP_
#define RM_BEHAVIOR_TREE__PLUGINS__ACTION__SUB_TARGET_HPP_

#include <chrono>
#include <memory>
#include <string>

#include "behaviortree_ros2/bt_topic_sub_node.hpp"
#include "rm_interfaces/msg/target.hpp"

namespace rm_behavior_tree
{

class SubTargetAction : public BT::RosTopicSubNode<rm_interfaces::msg::Target>
{
public:
  SubTargetAction(
    const std::string & name, const BT::NodeConfig & conf, const BT::RosNodeParams & params);

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({
      BT::InputPort<double>(
        "timeout_sec", 1.0,
        "Seconds without topic updates before resetting output target to untracked"),
      BT::OutputPort<rm_interfaces::msg::Target>("target", "Latest enemy target message"),
    });
  }

  BT::NodeStatus onTick(const std::shared_ptr<rm_interfaces::msg::Target> & last_msg) override;

private:
  bool initialized_empty_ = false;
  bool has_received_ = false;
  bool timed_out_ = false;
  std::chrono::steady_clock::time_point last_rx_time_;
};

}  // namespace rm_behavior_tree

#endif  // RM_BEHAVIOR_TREE__PLUGINS__ACTION__SUB_TARGET_HPP_
