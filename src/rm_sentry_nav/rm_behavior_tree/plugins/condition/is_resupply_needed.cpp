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
  const auto supply_msg = getInput<rm_interfaces::msg::IsSupply>("supply_message");

  bool ext_weakened = false;
  int revive_count = 0;
  int match_epoch = 0;
  int max_hp = 400;
  int max_bullet = 0;
  double low_hp_ratio = 0.20;
  double low_bullet_ratio = 0.05;
  double recover_hp_ratio = 0.90;
  double recover_bullet_ratio = 0.90;
  bool enable_bullet_resupply = true;
  bool strict_hp_recover = false;
  bool require_supply_after_revive = false;
  bool require_supply_for_weakened = false;
  bool require_both_recover = false;
  double supply_timeout_sec = 0.0;

  getInput("is_weakened", ext_weakened);
  getInput("revive_count", revive_count);
  getInput("match_epoch", match_epoch);
  getInput("max_hp", max_hp);
  getInput("max_bullet", max_bullet);
  getInput("low_hp_ratio", low_hp_ratio);
  getInput("low_bullet_ratio", low_bullet_ratio);
  getInput("recover_hp_ratio", recover_hp_ratio);
  getInput("recover_bullet_ratio", recover_bullet_ratio);
  getInput("enable_bullet_resupply", enable_bullet_resupply);
  getInput("strict_hp_recover", strict_hp_recover);
  getInput("require_supply_after_revive", require_supply_after_revive);
  getInput("require_supply_for_weakened", require_supply_for_weakened);
  getInput("require_both_recover", require_both_recover);
  getInput("supply_timeout_sec", supply_timeout_sec);
  max_hp = std::max(1, max_hp);

  // 新比赛局次开始时清空上一局残留的补给/虚弱锁存
  if (match_epoch > 0) {
    if (last_match_epoch_ > 0 && match_epoch != last_match_epoch_) {
      hp_latched_ = false;
      bullet_latched_ = false;
      post_revive_weakened_ = false;
      weakened_latched_ = false;
      visited_supply_while_weakened_ = false;
      timer_running_ = false;
      std::cout << "[IsResupplyNeeded] 检测到新局次 (match_epoch=" << match_epoch
                << ")，重置回补与虚弱锁存\n";
    }
    last_match_epoch_ = match_epoch;
  }

  const bool bullet_enabled = enable_bullet_resupply && (low_bullet_ratio > 0.0);
  bool has_bullet_msg = false;
  int bullet_rest_val = 0;
  if (bullet_enabled) {
    if (const auto bullet_msg = getInput<rm_interfaces::msg::BulletRest>("bullet_message")) {
      has_bullet_msg = true;
      bullet_rest_val = static_cast<int>(bullet_msg->bullet_rest);
      bullet_peak_ = std::max(bullet_peak_, bullet_rest_val);
    }
  } else {
    bullet_latched_ = false;
  }

  const int bullet_ref = max_bullet > 0 ? max_bullet : bullet_peak_;
  const bool bullet_known = bullet_enabled && has_bullet_msg && bullet_ref > 0;
  const double hp_ratio = hp_msg ? static_cast<double>(hp_msg->current_hp) / max_hp : 1.0;
  const double bullet_ratio =
    bullet_known ? static_cast<double>(bullet_rest_val) / bullet_ref : 1.0;

  constexpr double kEps = 1e-9;
  const bool was_latched =
    hp_latched_ || bullet_latched_ || post_revive_weakened_ || weakened_latched_;
  const bool was_weakened_active = post_revive_weakened_ || weakened_latched_;

  // 1. 复活边沿检测：复活后强制进入虚弱与回血锁存，必须赴补给区踩卡解除虚弱并回血达标
  if (revive_count > last_seen_revive_count_) {
    last_seen_revive_count_ = revive_count;
    if (require_supply_after_revive) {
      post_revive_weakened_ = true;
      hp_latched_ = true;
      visited_supply_while_weakened_ = false;
      std::cout << "[IsResupplyNeeded] 检测到战亡复活 (revive_count=" << revive_count
                << ") -> 锁存赴补给点解除虚弱并回血至 >" << (recover_hp_ratio * 100.0) << "%\n";
    }
  }

  // 2. 外部虚弱状态检测：任意时刻处于虚弱状态均锁存赴补给点解除虚弱并确保血量达标
  if (ext_weakened) {
    if (!weakened_latched_) {
      visited_supply_while_weakened_ = false;
    }
    weakened_latched_ = true;
    hp_latched_ = true;
  }

  // 3. 补给区 RFID 解除虚弱判定（在边沿触发之后检查，兼容在补给区内原地复活场景）
  const bool in_supply = supply_msg.has_value() && (supply_msg->is_supply != 0);
  if ((post_revive_weakened_ || weakened_latched_) && in_supply) {
    visited_supply_while_weakened_ = true;
  }
  if (post_revive_weakened_ && visited_supply_while_weakened_ && !ext_weakened) {
    post_revive_weakened_ = false;
  }
  if (weakened_latched_ && !ext_weakened) {
    if (
      !require_supply_for_weakened || !supply_msg.has_value() || visited_supply_while_weakened_)
    {
      weakened_latched_ = false;
    }
  }
  const bool weakness_active = post_revive_weakened_ || weakened_latched_ || ext_weakened;
  if (!weakness_active) {
    visited_supply_while_weakened_ = false;
    if (was_weakened_active) {
      std::cout << "[IsResupplyNeeded] 虚弱状态已解除 (in_supply=" << in_supply
                << ", hp=" << (hp_msg ? hp_msg->current_hp : -1) << "/" << max_hp << ")\n";
    }
  }

  // 4. 低血 / 低弹触发条件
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

  // 5. 血量 / 弹量解除条件（虚弱状态未解除前绝不解除血量锁存）
  const bool hp_recovered = !hp_msg.has_value() ||
    (strict_hp_recover ? (hp_ratio > recover_hp_ratio + kEps)
                       : (hp_ratio + kEps >= recover_hp_ratio));
  if (hp_latched_ && !weakness_active && hp_recovered) {
    hp_latched_ = false;
  }
  if (bullet_latched_ && (!bullet_known || (bullet_ratio + kEps >= recover_bullet_ratio))) {
    bullet_latched_ = false;
  }

  bool is_latched = hp_latched_ || bullet_latched_ || weakness_active;

  // 6. 可选补给区最长停留超时兜底（虚弱未解除时不跳过）
  bool timeout = false;
  if (is_latched && !weakness_active && supply_timeout_sec > 0.0) {
    const bool in_supply_for_timer = supply_msg ? (supply_msg->is_supply != 0) : true;
    const auto now = std::chrono::steady_clock::now();
    if (in_supply_for_timer && !timer_running_) {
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
    std::cout << "[IsResupplyNeeded] 触发赴补给点: hp=" << (hp_msg ? hp_msg->current_hp : -1)
              << "/" << max_hp << " (hp_latched=" << hp_latched_
              << ", bullet_latched=" << bullet_latched_
              << ", post_revive_weakened=" << post_revive_weakened_
              << ", ext_weakened=" << ext_weakened << ")\n";
  } else if (was_latched && !is_latched) {
    timer_running_ = false;
    std::cout << "[IsResupplyNeeded] 补给/解虚弱完成" << (timeout ? "(超时)" : "")
              << ": hp=" << (hp_msg ? hp_msg->current_hp : -1) << "/" << max_hp
              << " -> 重新出发\n";
  }

  return is_latched ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

}  // namespace rm_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<rm_behavior_tree::IsResupplyNeededCondition>("IsResupplyNeeded");
}
