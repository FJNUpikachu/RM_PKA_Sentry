#ifndef RM_BEHAVIOR_TREE__PLUGINS__CONDITION__IS_RESUPPLY_NEEDED_HPP_
#define RM_BEHAVIOR_TREE__PLUGINS__CONDITION__IS_RESUPPLY_NEEDED_HPP_

#include <chrono>
#include <string>

#include "behaviortree_cpp/condition_node.h"
#include "rm_interfaces/msg/bullet_rest.hpp"
#include "rm_interfaces/msg/current_hp.hpp"
#include "rm_interfaces/msg/is_supply.hpp"

namespace rm_behavior_tree
{

/**
 * @brief 带滞回锁存的「需要回补给」条件节点（按百分比判定，RMUL 2027 策略）
 *
 * - 未锁存：血量 < low_hp_ratio * max_hp 或 弹量 < low_bullet_ratio * max_bullet → 锁存，返回 SUCCESS
 * - 已锁存：血量 >= recover_hp_ratio * max_hp 且 弹量 >= recover_bullet_ratio * max_bullet → 解锁，返回 FAILURE
 * - max_bullet <= 0 时自动以比赛中观测到的允许发弹量峰值作为满弹参考（峰值为 0 时不参与判定）
 * - supply_timeout_sec > 0 时，锁存后在补给区（is_supply==1，缺失时从锁存起算）停留超时强制解锁，防止弹量无法补满时卡死
 */
class IsResupplyNeededCondition : public BT::ConditionNode
{
public:
  IsResupplyNeededCondition(const std::string & name, const BT::NodeConfig & config);

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<rm_interfaces::msg::CurrentHP>("hp_message", "{current_hp}", "当前血量"),
      BT::InputPort<rm_interfaces::msg::BulletRest>(
        "bullet_message", "{bullet_rest}", "允许发弹量"),
      BT::InputPort<rm_interfaces::msg::IsSupply>(
        "supply_message", "{is_supply}", "是否位于补给区（仅用于超时计时，可不接）"),
      BT::InputPort<int>("max_hp", 400, "血量上限"),
      BT::InputPort<int>("max_bullet", 0, "满弹参考值；<=0 自动取比赛中观测峰值"),
      BT::InputPort<double>("low_hp_ratio", 0.20, "低于该血量比例触发回补"),
      BT::InputPort<double>("low_bullet_ratio", 0.05, "低于该弹量比例触发回补"),
      BT::InputPort<double>("recover_hp_ratio", 0.90, "血量恢复到该比例以上方可离开"),
      BT::InputPort<double>("recover_bullet_ratio", 0.90, "弹量恢复到该比例以上方可离开"),
      BT::InputPort<bool>(
        "require_both_recover", false,
        "false(默认): 血量与弹量各自独立施密特滞回锁存，避免单缺血时因弹量未补满卡死；"
        "true: 任一触发后需血量与弹量均达到 90% 以上才离开"),
      BT::InputPort<double>("supply_timeout_sec", 0.0, "补给区最长停留时间，<=0 不限制"),
    };
  }

  BT::NodeStatus tick() override;

private:
  bool hp_latched_ = false;
  bool bullet_latched_ = false;
  int bullet_peak_ = 0;
  bool timer_running_ = false;
  std::chrono::steady_clock::time_point timer_start_;
};

}  // namespace rm_behavior_tree

#endif  // RM_BEHAVIOR_TREE__PLUGINS__CONDITION__IS_RESUPPLY_NEEDED_HPP_
