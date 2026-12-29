#include "rm_behavior_tree/plugins/action/auto_resurrect.hpp"

namespace rm_behavior_tree
{

AutoResurrect::AutoResurrect(
  const std::string & name, const BT::NodeConfig & conf, const BT::RosNodeParams & params)
: BT::StatefulActionNode(name, conf), node_(params.nh)
{
  ensureRosInterfaces();
}

uint32_t AutoResurrect::packRawSentryCmd(const rm_interfaces::msg::SentryCmd & cmd)
{
  uint32_t raw = 0u;
  if (cmd.confirm_resurrect) {
    raw |= (1u << 0);
  }
  if (cmd.confirm_instant_resurrect) {
    raw |= (1u << 1);
  }
  raw |= (static_cast<uint32_t>(cmd.projectile_exchange_target) & 0x7FFu) << 2;
  raw |= (static_cast<uint32_t>(cmd.remote_projectile_exchange_req) & 0x0Fu) << 13;
  raw |= (static_cast<uint32_t>(cmd.remote_hp_exchange_req) & 0x0Fu) << 17;
  raw |= (static_cast<uint32_t>(cmd.posture_cmd) & 0x07u) << 21;
  if (cmd.confirm_energy_activate) {
    raw |= (1u << 24);
  }
  return raw;
}

const char * AutoResurrect::decisionModeToString(DecisionMode mode)
{
  switch (mode) {
    case DecisionMode::OUTSIDE_MATCH:
      return "OUTSIDE_MATCH";
    case DecisionMode::WAIT_COUNTDOWN:
      return "WAIT_COUNTDOWN";
    case DecisionMode::FREE_RESURRECT:
      return "FREE_RESURRECT";
    case DecisionMode::INSTANT_RESURRECT:
      return "INSTANT_RESURRECT";
    default:
      return "UNKNOWN";
  }
}

bool AutoResurrect::ensureRosInterfaces()
{
  auto node = node_.lock();
  if (!node) {
    return false;
  }

  std::string cmd_topic = "sentry_cmd";
  getInput("cmd_topic", cmd_topic);
  if (cmd_topic.empty()) {
    cmd_topic = "sentry_cmd";
  }
  if (!cmd_pub_ || current_cmd_topic_ != cmd_topic) {
    cmd_pub_ = node->create_publisher<rm_interfaces::msg::SentryCmd>(cmd_topic, 10);
    current_cmd_topic_ = cmd_topic;
  }

  std::string cmd_vel_topic = "cmd_vel";
  getInput("cmd_vel_topic", cmd_vel_topic);
  if (cmd_vel_topic.empty()) {
    cmd_vel_topic = "cmd_vel";
  }
  if (!cmd_vel_pub_ || current_cmd_vel_topic_ != cmd_vel_topic) {
    cmd_vel_pub_ = node->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic, 10);
    current_cmd_vel_topic_ = cmd_vel_topic;
  }

  std::string nav_action_name = "navigate_to_pose";
  getInput("nav_action_name", nav_action_name);
  if (nav_action_name.empty()) {
    nav_action_name = "navigate_to_pose";
  }
  if (!nav_client_ || current_nav_action_name_ != nav_action_name) {
    if (!callback_group_) {
      callback_group_ =
        node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
      callback_executor_.add_callback_group(callback_group_, node->get_node_base_interface());
    }
    nav_client_ =
      rclcpp_action::create_client<NavigateToPose>(node, nav_action_name, callback_group_);
    current_nav_action_name_ = nav_action_name;
  }

  return true;
}

void AutoResurrect::cancelAllNavGoals()
{
  auto node = node_.lock();
  if (!node || !nav_client_) {
    return;
  }

  if (!nav_client_->action_server_is_ready()) {
    if (!nav_client_->wait_for_action_server(std::chrono::milliseconds(20))) {
      return;
    }
  }

  try {
    auto future_cancel = nav_client_->async_cancel_all_goals();
    callback_executor_.spin_until_future_complete(
      future_cancel, std::chrono::milliseconds(50));
  } catch (const std::exception & e) {
    RCLCPP_WARN(
      node->get_logger(), "AutoResurrect: async_cancel_all_goals exception ignored: %s",
      e.what());
  }
}

void AutoResurrect::publishZeroVelocity()
{
  if (cmd_vel_pub_) {
    geometry_msgs::msg::Twist zero_twist;
    cmd_vel_pub_->publish(zero_twist);
    last_zero_vel_time_ = std::chrono::steady_clock::now();
  }
}

void AutoResurrect::stepResurrectLogic()
{
  auto node = node_.lock();
  if (!node || !cmd_pub_) {
    return;
  }

  bool enable_instant_resurrect = true;
  bool force_instant_resurrect = false;
  int min_gold_reserve = 0;
  int max_instant_resurrect_cost = 1000;
  int instant_revive_remain_time_sec = 120;
  bool revive_when_outpost_down = true;
  int base_crisis_hp = 5000;
  double cmd_publish_rate_hz = 2.0;

  getInput("enable_instant_resurrect", enable_instant_resurrect);
  getInput("force_instant_resurrect", force_instant_resurrect);
  getInput("min_gold_reserve", min_gold_reserve);
  getInput("max_instant_resurrect_cost", max_instant_resurrect_cost);
  getInput("instant_revive_remain_time_sec", instant_revive_remain_time_sec);
  getInput("revive_when_outpost_down", revive_when_outpost_down);
  getInput("base_crisis_hp", base_crisis_hp);
  getInput("cmd_publish_rate_hz", cmd_publish_rate_hz);

  bool in_match = true;
  if (auto gp_msg = getInput<rm_interfaces::msg::GameProgress>("game_progress")) {
    in_match = (gp_msg->game_progress == 4);
  }

  auto info_opt = getInput<rm_interfaces::msg::SentryInfo>("sentry_info");

  rm_interfaces::msg::SentryCmd cmd;
  if (info_opt) {
    // Preserve server-acknowledged monotonic counters (bits 2..20)
    cmd.projectile_exchange_target = info_opt->exchanged_projectile_allowance;
    cmd.remote_projectile_exchange_req = info_opt->remote_projectile_exchange_count;
    cmd.remote_hp_exchange_req = info_opt->remote_hp_exchange_count;
  }

  DecisionMode mode = DecisionMode::WAIT_COUNTDOWN;
  bool outpost_down = false;

  if (!in_match) {
    mode = DecisionMode::OUTSIDE_MATCH;
  } else if (info_opt && info_opt->can_free_resurrect) {
    mode = DecisionMode::FREE_RESURRECT;
    cmd.confirm_resurrect = true;
  } else if (info_opt && enable_instant_resurrect && info_opt->can_instant_resurrect) {
    const auto & info = info_opt.value();
    const int cost = static_cast<int>(info.instant_resurrect_cost);
    const int gold = static_cast<int>(info.remaining_gold_coin);
    const bool affordable =
      (cost <= max_instant_resurrect_cost) && (gold >= cost + min_gold_reserve);

    if (revive_when_outpost_down) {
      if (auto op_msg = getInput<rm_interfaces::msg::OutpostHP>("outpost_hp")) {
        outpost_down = (op_msg->outpost_hp == 0);
      }
    }
    const bool endgame_urgent =
      (info.stage_remain_time > 0) &&
      (static_cast<int>(info.stage_remain_time) <= instant_revive_remain_time_sec);
    const bool base_urgent =
      (info.base_hp > 0) && (static_cast<int>(info.base_hp) < base_crisis_hp);
    const bool urgent =
      force_instant_resurrect || endgame_urgent || outpost_down || base_urgent;

    if (affordable && urgent) {
      mode = DecisionMode::INSTANT_RESURRECT;
      cmd.confirm_instant_resurrect = true;
    } else {
      mode = DecisionMode::WAIT_COUNTDOWN;
    }
  }

  cmd.raw_cmd = packRawSentryCmd(cmd);

  const auto now = std::chrono::steady_clock::now();
  const double elapsed_cmd =
    std::chrono::duration<double>(now - last_cmd_pub_time_).count();
  const double pub_period =
    (cmd_publish_rate_hz > 0.05) ? (1.0 / cmd_publish_rate_hz) : 0.5;

  const bool state_changed =
    (!has_published_cmd_) || (mode != last_decision_) ||
    (cmd.raw_cmd != last_sent_cmd_.raw_cmd);
  const bool periodic_due =
    (mode == DecisionMode::FREE_RESURRECT || mode == DecisionMode::INSTANT_RESURRECT) &&
    (elapsed_cmd >= pub_period);

  if (state_changed || periodic_due) {
    cmd_pub_->publish(cmd);
    setOutput("sentry_cmd_out", cmd);
    last_sent_cmd_ = cmd;
    last_cmd_pub_time_ = now;
    has_published_cmd_ = true;

    if (state_changed) {
      if (mode == DecisionMode::FREE_RESURRECT) {
        RCLCPP_INFO(
          node->get_logger(),
          "AutoResurrect: can_free_resurrect=1 -> publishing 0x0120 confirm_resurrect=1 "
          "(raw=0x%08X)",
          cmd.raw_cmd);
      } else if (mode == DecisionMode::INSTANT_RESURRECT && info_opt) {
        RCLCPP_INFO(
          node->get_logger(),
          "AutoResurrect: instant resurrect triggered (cost=%u, gold=%u, remain=%us, "
          "outpost_down=%d, base_hp=%u) -> publishing 0x0120 confirm_instant_resurrect=1 "
          "(raw=0x%08X)",
          info_opt->instant_resurrect_cost, info_opt->remaining_gold_coin,
          info_opt->stage_remain_time, static_cast<int>(outpost_down), info_opt->base_hp,
          cmd.raw_cmd);
      } else if (mode == DecisionMode::WAIT_COUNTDOWN) {
        RCLCPP_INFO(
          node->get_logger(),
          "AutoResurrect: suspended & waiting respawn countdown (raw=0x%08X)", cmd.raw_cmd);
      }
    }
    last_decision_ = mode;
  }
}

BT::NodeStatus AutoResurrect::onStart()
{
  if (!rclcpp::ok() || !ensureRosInterfaces()) {
    return BT::NodeStatus::FAILURE;
  }

  death_start_time_ = std::chrono::steady_clock::now();
  has_published_cmd_ = false;
  last_decision_ = DecisionMode::WAIT_COUNTDOWN;

  bool in_match = true;
  if (auto gp_msg = getInput<rm_interfaces::msg::GameProgress>("game_progress")) {
    in_match = (gp_msg->game_progress == 4);
  }
  died_in_match_ = in_match;

  cancelAllNavGoals();

  bool publish_zero_cmd_vel = true;
  getInput("publish_zero_cmd_vel", publish_zero_cmd_vel);
  if (publish_zero_cmd_vel) {
    publishZeroVelocity();
  }

  if (auto node = node_.lock()) {
    RCLCPP_INFO(
      node->get_logger(),
      "AutoResurrect: sentry DEAD (hp<=0) -> canceled Nav2 goals and suspended movement.");
  }

  stepResurrectLogic();
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus AutoResurrect::onRunning()
{
  if (!rclcpp::ok() || !ensureRosInterfaces()) {
    return BT::NodeStatus::FAILURE;
  }

  callback_executor_.spin_some();

  if (!died_in_match_) {
    if (auto gp_msg = getInput<rm_interfaces::msg::GameProgress>("game_progress")) {
      if (gp_msg->game_progress == 4) {
        died_in_match_ = true;
      }
    }
  }

  bool publish_zero_cmd_vel = true;
  getInput("publish_zero_cmd_vel", publish_zero_cmd_vel);
  if (publish_zero_cmd_vel) {
    const auto now = std::chrono::steady_clock::now();
    const double elapsed_vel =
      std::chrono::duration<double>(now - last_zero_vel_time_).count();
    if (elapsed_vel >= 0.1) {
      publishZeroVelocity();
    }
  }

  stepResurrectLogic();
  return BT::NodeStatus::RUNNING;
}

void AutoResurrect::onHalted()
{
  rm_interfaces::msg::SentryCmd clear_cmd;
  if (auto info_opt = getInput<rm_interfaces::msg::SentryInfo>("sentry_info")) {
    clear_cmd.projectile_exchange_target = info_opt->exchanged_projectile_allowance;
    clear_cmd.remote_projectile_exchange_req = info_opt->remote_projectile_exchange_count;
    clear_cmd.remote_hp_exchange_req = info_opt->remote_hp_exchange_count;
  }
  clear_cmd.confirm_resurrect = false;
  clear_cmd.confirm_instant_resurrect = false;
  clear_cmd.raw_cmd = packRawSentryCmd(clear_cmd);

  if (cmd_pub_) {
    cmd_pub_->publish(clear_cmd);
  }
  setOutput("sentry_cmd_out", clear_cmd);
  last_sent_cmd_ = clear_cmd;
  has_published_cmd_ = false;

  bool current_in_match = true;
  if (auto gp_msg = getInput<rm_interfaces::msg::GameProgress>("game_progress")) {
    current_in_match = (gp_msg->game_progress == 4);
  }
  if (rclcpp::ok() && died_in_match_ && current_in_match) {
    ++revive_count_;
    setOutput("revive_count", revive_count_);
  }
  died_in_match_ = false;

  if (auto node = node_.lock()) {
    const double dead_duration =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - death_start_time_).count();
    RCLCPP_INFO(
      node->get_logger(),
      "AutoResurrect: sentry REVIVED after %.2f s (last_mode=%s, revive_count=%d) -> cleared "
      "0x0120 resurrect bits (raw=0x%08X) and resuming combat tree.",
      dead_duration, decisionModeToString(last_decision_), revive_count_, clear_cmd.raw_cmd);
  }
}

}  // namespace rm_behavior_tree

#include "behaviortree_ros2/plugins.hpp"
CreateRosNodePlugin(rm_behavior_tree::AutoResurrect, "AutoResurrect");
