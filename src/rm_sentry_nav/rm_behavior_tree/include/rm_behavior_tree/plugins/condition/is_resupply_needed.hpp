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
 * @brief 带滞回锁存与复活/虚弱强制解除机制的「需要回补给」条件节点（RMUL 2027 策略）
 *
 * - 低血触发：血量 < low_hp_ratio * max_hp → 锁存，返回 SUCCESS
 * - 低弹触发（仅 enable_bullet_resupply=true 且 low_bullet_ratio>0 时生效）：
 *   弹量 < low_bullet_ratio * max_bullet → 锁存，返回 SUCCESS；RMUL 2027 局内不可补弹应置 enable_bullet_resupply=false
 * - 复活后/虚弱触发（require_supply_after_revive=true 且 revive_count 递增，或外部 is_weakened=true）：
 *   立即锁存虚弱与回血需求，必须前往补给点检测到补给区 RFID（is_supply != 0）解除虚弱（且外部 is_weakened=false），
 *   并同时恢复至血量 > recover_hp_ratio * max_hp（strict_hp_recover=true 时严格大于 90%）才解锁重新出发
 * - match_epoch 递增（新局开始）时自动清空上一局残留的补给/虚弱锁存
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
        "bullet_message", "{bullet_rest}", "允许发弹量（可选，enable_bullet_resupply=false 时忽略）"),
      BT::InputPort<rm_interfaces::msg::IsSupply>(
        "supply_message", "{is_supply}", "是否位于补给区 RFID（用于复活后解除虚弱及超时计时）"),
      BT::InputPort<bool>(
        "is_weakened", false, "外部虚弱状态标志（true 时必须前往补给点解除虚弱且血量达标）"),
      BT::InputPort<int>(
        "revive_count", 0, "战亡复活单调计数（来自 AutoResurrect；递增时锁存复活后虚弱与回血需求）"),
      BT::InputPort<int>(
        "match_epoch", 0, "比赛局次编号（来自 IsGameTime；变化时清空上一局残留锁存）"),
      BT::InputPort<int>("max_hp", 400, "血量上限"),
      BT::InputPort<int>("max_bullet", 0, "满弹参考值；<=0 自动取比赛中观测峰值"),
      BT::InputPort<double>("low_hp_ratio", 0.20, "低于该血量比例触发回补"),
      BT::InputPort<double>("low_bullet_ratio", 0.05, "低于该弹量比例触发回补（<=0 不启用）"),
      BT::InputPort<double>("recover_hp_ratio", 0.90, "血量恢复超过/达到该比例方可离开"),
      BT::InputPort<double>("recover_bullet_ratio", 0.90, "弹量恢复到该比例以上方可离开"),
      BT::InputPort<bool>(
        "enable_bullet_resupply", true,
        "是否启用低弹回补判定；RMUL 2027 局内不可补弹应设为 false"),
      BT::InputPort<bool>(
        "strict_hp_recover", false,
        "true: 血量必须严格大于 recover_hp_ratio (>90%) 方可离开；false: >= recover_hp_ratio"),
      BT::InputPort<bool>(
        "require_supply_after_revive", false,
        "true: 复活后(revive_count 递增)自动进入虚弱锁存，必须检测到补给区 RFID 解除虚弱且血量达标才离开"),
      BT::InputPort<bool>(
        "require_supply_for_weakened", false,
        "true: 外部 is_weakened 解除时也要求本次锁存期间已检测到补给区 RFID；false: 外部 is_weakened=false 即视为已解除"),
      BT::InputPort<bool>(
        "require_both_recover", false,
        "false(默认): 血量与弹量各自独立施密特滞回锁存；true: 任一触发后需双项均达标才离开"),
      BT::InputPort<double>("supply_timeout_sec", 0.0, "补给区最长停留时间，<=0 不限制（虚弱未解除时不生效）"),
    };
  }

  BT::NodeStatus tick() override;

private:
  bool hp_latched_ = false;
  bool bullet_latched_ = false;
  bool post_revive_weakened_ = false;
  bool weakened_latched_ = false;
  bool visited_supply_while_weakened_ = false;
  int last_seen_revive_count_ = 0;
  int last_match_epoch_ = 0;
  int bullet_peak_ = 0;
  bool timer_running_ = false;
  std::chrono::steady_clock::time_point timer_start_;
};

}  // namespace rm_behavior_tree

#endif  // RM_BEHAVIOR_TREE__PLUGINS__CONDITION__IS_RESUPPLY_NEEDED_HPP_
