#include "rm_behavior_tree/plugins/condition/is_resupply_needed.hpp"

#include <algorithm>
#include <iostream>

namespace rm_behavior_tree
{

IsResupplyNeededCondition::IsResupplyNeededCondition(
  const std::string & name, const BT::NodeConfig & config)
: BT::ConditionNode(name, config)
{
}

BT::NodeStatus IsResupplyNeededCondition::tick()
{
  const auto hp_msg = getInput<rm_interfaces::msg::CurrentHP>("hp_message");
  const auto bullet_msg = getInput<rm_interfaces::msg::BulletRest>("bullet_message");
  const auto supply_msg = getInput<rm_interfaces::msg::IsSupply>("supply_message");

  int max_hp = 400;
  int max_bullet = 0;
  double low_hp_ratio = 0.20;
  double low_bullet_ratio = 0.05;
  double recover_hp_ratio = 0.90;
  double recover_bullet_ratio = 0.90;
  bool require_both_recover = false;
  double supply_timeout_sec = 0.0;
  getInput("max_hp", max_hp);
  getInput("max_bullet", max_bullet);
  getInput("low_hp_ratio", low_hp_ratio);
  getInput("low_bullet_ratio", low_bullet_ratio);
  getInput("recover_hp_ratio", recover_hp_ratio);
  getInput("recover_bullet_ratio", recover_bullet_ratio);
  getInput("require_both_recover", require_both_recover);
  getInput("supply_timeout_sec", supply_timeout_sec);
  max_hp = std::max(1, max_hp);

  // 满弹参考：显式配置优先，否则自动以比赛中观测到的最大发弹量为基准
  if (bullet_msg) {
    bullet_peak_ = std::max(bullet_peak_, static_cast<int>(bullet_msg->bullet_rest));
  }
  const int bullet_ref = max_bullet > 0 ? max_bullet : bullet_peak_;
  const bool bullet_known = bullet_msg.has_value() && bullet_ref > 0;
  const double hp_ratio = hp_msg ? static_cast<double>(hp_msg->current_hp) / max_hp : 1.0;
  const double bullet_ratio =
    bullet_known ? static_cast<double>(bullet_msg->bullet_rest) / bullet_ref : 1.0;

  constexpr double kEps = 1e-9;
  const bool was_latched = hp_latched_ || bullet_latched_;

  // 触发条件：血量 < low_hp_ratio 或 弹量 < low_bullet_ratio
  const bool hp_low = hp_msg.has_value() && (hp_ratio + kEps < low_hp_ratio);
  const bool bullet_low = bullet_known && (bullet_ratio + kEps < low_bullet_ratio);

  if (hp_low) {
    hp_latched_ = true;
    if (require_both_recover && bullet_known) {
      bullet_latched_ = true;
    }
  }
  if (bullet_low) {
    bullet_latched_ = true;
    if (require_both_recover && hp_msg.has_value()) {
      hp_latched_ = true;
    }
  }

  // 解除条件：血量 >= recover_hp_ratio / 弹量 >= recover_bullet_ratio
  if (hp_latched_ && (!hp_msg.has_value() || (hp_ratio + kEps >= recover_hp_ratio))) {
    hp_latched_ = false;
  }
  if (bullet_latched_ && (!bullet_known || (bullet_ratio + kEps >= recover_bullet_ratio))) {
    bullet_latched_ = false;
  }

  bool is_latched = hp_latched_ || bullet_latched_;

  // 可选补给区最长停留超时兜底
  bool timeout = false;
  if (is_latched && supply_timeout_sec > 0.0) {
    const bool in_supply = supply_msg ? (supply_msg->is_supply != 0) : true;
    const auto now = std::chrono::steady_clock::now();
    if (in_supply && !timer_running_) {
      timer_running_ = true;
      timer_start_ = now;
    }
    if (timer_running_) {
      timeout = std::chrono::duration<double>(now - timer_start_).count() >= supply_timeout_sec;
    }
    if (timeout) {
      hp_latched_ = false;
      bullet_latched_ = false;
      is_latched = false;
    }
  }

  if (!was_latched && is_latched) {
    timer_running_ = false;
    std::cout << "[IsResupplyNeeded] 触发回补: hp=" << (hp_msg ? hp_msg->current_hp : -1) << "/"
              << max_hp << " bullet=" << (bullet_msg ? bullet_msg->bullet_rest : -1) << "/"
              << bullet_ref << " (hp_latched=" << hp_latched_
              << ", bullet_latched=" << bullet_latched_ << ")\n";
  } else if (was_latched && !is_latched) {
    timer_running_ = false;
    std::cout << "[IsResupplyNeeded] 补给完成" << (timeout ? "(超时)" : "")
              << ": hp=" << (hp_msg ? hp_msg->current_hp : -1) << "/" << max_hp
              << " bullet=" << (bullet_msg ? bullet_msg->bullet_rest : -1) << "/" << bullet_ref
              << '\n';
  }

  return is_latched ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

}  // namespace rm_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<rm_behavior_tree::IsResupplyNeededCondition>("IsResupplyNeeded");
}
