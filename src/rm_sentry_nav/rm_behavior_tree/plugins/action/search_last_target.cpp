#include "rm_behavior_tree/plugins/action/search_last_target.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <sstream>
#include <vector>

#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "visualization_msgs/msg/marker.hpp"

namespace rm_behavior_tree
{

namespace
{

double dist2D(const geometry_msgs::msg::Point & a, const geometry_msgs::msg::Point & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

std::string trimStr(const std::string & s)
{
  const auto first = s.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return "";
  }
  const auto last = s.find_last_not_of(" \t\r\n");
  return s.substr(first, last - first + 1);
}

visualization_msgs::msg::Marker makeRingMarker(
  const std::string & frame_id, const std::string & ns, int id,
  const geometry_msgs::msg::Point & center, double radius, double z, double width, float r,
  float g, float b, float a)
{
  visualization_msgs::msg::Marker m;
  m.header.frame_id = frame_id;
  m.ns = ns;
  m.id = id;
  m.type = visualization_msgs::msg::Marker::LINE_STRIP;
  m.action = visualization_msgs::msg::Marker::ADD;
  m.pose.orientation.w = 1.0;
  m.scale.x = width;
  m.color.r = r;
  m.color.g = g;
  m.color.b = b;
  m.color.a = a;

  constexpr int kSegments = 48;
  m.points.reserve(kSegments + 1);
  for (int i = 0; i <= kSegments; ++i) {
    const double ang = static_cast<double>(i) * 2.0 * M_PI / static_cast<double>(kSegments);
    geometry_msgs::msg::Point pt;
    pt.x = center.x + radius * std::cos(ang);
    pt.y = center.y + radius * std::sin(ang);
    pt.z = z;
    m.points.push_back(pt);
  }
  return m;
}

}  // namespace

SearchLastTarget::SearchLastTarget(
  const std::string & name, const BT::NodeConfig & conf, const BT::RosNodeParams & params)
: BT::StatefulActionNode(name, conf),
  node_(params.nh),
  default_action_name_(
    params.default_port_value.empty() ? "navigate_to_pose" : params.default_port_value)
{
  ensureRosInterfaces(readConfig());
}

bool SearchLastTarget::parseFixedAnchor(const std::string & str, Point & out_point)
{
  std::string lowered = trimStr(str);
  if (lowered.empty()) {
    return false;
  }
  std::transform(lowered.begin(), lowered.end(), lowered.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  if (
    lowered == "self" || lowered == "robot" || lowered == "current" || lowered == "none" ||
    lowered == "free" || lowered == "off")
  {
    return false;
  }

  std::vector<double> vals;
  std::stringstream ss(lowered);
  std::string item;
  while (std::getline(ss, item, ';')) {
    const std::string token = trimStr(item);
    if (token.empty()) {
      continue;
    }
    try {
      vals.push_back(std::stod(token));
    } catch (const std::exception &) {
      return false;
    }
  }

  if (vals.size() < 2) {
    return false;
  }
  out_point.x = vals[0];
  out_point.y = vals[1];
  out_point.z = vals.size() >= 3 ? vals[2] : 0.0;
  return true;
}

SearchLastTarget::ReturnMode SearchLastTarget::parseReturnMode(const std::string & str)
{
  std::string lowered = trimStr(str);
  std::transform(lowered.begin(), lowered.end(), lowered.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  if (lowered == "origin" || lowered == "start" || lowered == "pursuit_origin") {
    return ReturnMode::ORIGIN;
  }
  return ReturnMode::LOSS_POSE;
}

bool SearchLastTarget::selectReturnPose(const Config & cfg, PoseStamped & out_pose) const
{
  if (!cfg.return_to_origin || !active_state_) {
    return false;
  }
  if (cfg.return_mode == ReturnMode::ORIGIN) {
    if (active_state_->has_origin_pose) {
      out_pose = active_state_->origin_pose;
      return true;
    }
    return false;
  }

  // Default: ReturnMode::LOSS_POSE — robot pose at the exact instant of losing target lock
  if (active_state_->has_loss_robot_pose) {
    out_pose = active_state_->loss_robot_pose;
    return true;
  }
  if (active_state_->has_disengage_robot_pose) {
    out_pose = active_state_->disengage_robot_pose;
    return true;
  }
  return false;
}

SearchLastTarget::Config SearchLastTarget::readConfig() const
{
  Config cfg;
  cfg.action_name = default_action_name_;

  std::string anchor_str;
  if (getInput("anchor_pose", anchor_str)) {
    cfg.use_fixed_anchor = parseFixedAnchor(anchor_str, cfg.anchor_point);
  }
  getInput("move_radius", cfg.move_radius);
  getInput("sense_radius", cfg.sense_radius);
  getInput("cost_threshold", cfg.cost_threshold);
  getInput("los_obstacle_cost", cfg.los_obstacle_cost);
  getInput("dwell_sec", cfg.dwell_sec);
  getInput("nav_timeout_sec", cfg.nav_timeout_sec);
  getInput("return_to_origin", cfg.return_to_origin);

  std::string return_mode_str;
  if (getInput("return_mode", return_mode_str)) {
    cfg.return_mode = parseReturnMode(return_mode_str);
  }

  std::string action_name;
  if (getInput("action_name", action_name) && !action_name.empty()) {
    cfg.action_name = action_name;
  }
  std::string topic_name;
  if (getInput("topic_name", topic_name) && !topic_name.empty()) {
    cfg.topic_name = topic_name;
  }
  getInput("visualize", cfg.visualize);
  std::string fence_str;
  if (getInput("fence_half_plane", fence_str)) {
    cfg.fence = HalfPlaneFence::parse(fence_str);
  }

  cfg.dwell_sec = std::max(0.0, cfg.dwell_sec);
  cfg.nav_timeout_sec = std::max(1.0, cfg.nav_timeout_sec);
  return cfg;
}

bool SearchLastTarget::ensureRosInterfaces(const Config & cfg)
{
  auto node = node_.lock();
  if (!node) {
    return false;
  }

  if (!callback_group_) {
    callback_group_ =
      node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    callback_executor_.add_callback_group(callback_group_, node->get_node_base_interface());
  }

  if (!action_client_ || current_action_name_ != cfg.action_name) {
    action_client_ =
      rclcpp_action::create_client<NavigateToPose>(node, cfg.action_name, callback_group_);
    current_action_name_ = cfg.action_name;
  }

  if (!marker_pub_ || current_topic_name_ != cfg.topic_name) {
    marker_pub_ =
      node->create_publisher<visualization_msgs::msg::MarkerArray>(cfg.topic_name, 5);
    current_topic_name_ = cfg.topic_name;
  }

  return true;
}

bool SearchLastTarget::dispatchGoal(const PoseStamped & goal_pose, const char * tag)
{
  auto node = node_.lock();
  if (!node || !action_client_) {
    return false;
  }

  if (!action_client_->action_server_is_ready()) {
    if (!action_client_->wait_for_action_server(std::chrono::milliseconds(50))) {
      RCLCPP_WARN_THROTTLE(
        node->get_logger(), *node->get_clock(), 2000,
        "SearchLastTarget: action server '%s' is not ready.", current_action_name_.c_str());
      return false;
    }
  }

  const uint64_t seq = ++goal_seq_;
  pending_result_ = false;
  goal_rejected_ = false;
  last_result_code_ = rclcpp_action::ResultCode::UNKNOWN;
  active_goal_handle_.reset();

  NavigateToPose::Goal goal_msg;
  goal_msg.pose = goal_pose;
  if (goal_msg.pose.header.frame_id.empty()) {
    goal_msg.pose.header.frame_id = "map";
  }
  goal_msg.pose.header.stamp = node->now();

  ActionClient::SendGoalOptions options;
  options.goal_response_callback = [this, seq](const GoalHandle::SharedPtr & handle) {
    if (seq != goal_seq_) {
      return;
    }
    if (!handle) {
      goal_rejected_ = true;
      if (auto n = node_.lock()) {
        RCLCPP_WARN(n->get_logger(), "SearchLastTarget: goal rejected by Nav2.");
      }
      return;
    }
    active_goal_handle_ = handle;
  };

  options.result_callback = [this, seq](const GoalHandle::WrappedResult & result) {
    if (seq != goal_seq_) {
      return;
    }
    pending_result_ = true;
    last_result_code_ = result.code;
    active_goal_handle_.reset();
  };

  action_client_->async_send_goal(goal_msg, options);

  RCLCPP_INFO(
    node->get_logger(), "SearchLastTarget: dispatching %s goal [%.2f, %.2f] (seq=%lu)", tag,
    goal_msg.pose.pose.position.x, goal_msg.pose.pose.position.y, seq);
  return true;
}

void SearchLastTarget::cancelCurrentGoal()
{
  ++goal_seq_;
  callback_executor_.spin_some();
  if (!action_client_) {
    active_goal_handle_.reset();
    return;
  }

  try {
    if (active_goal_handle_) {
      auto future_cancel = action_client_->async_cancel_goal(active_goal_handle_);
      callback_executor_.spin_until_future_complete(
        future_cancel, std::chrono::milliseconds(50));
    } else if (action_client_->action_server_is_ready()) {
      auto future_cancel_all = action_client_->async_cancel_all_goals();
      callback_executor_.spin_until_future_complete(
        future_cancel_all, std::chrono::milliseconds(50));
    }
  } catch (const std::exception & e) {
    if (auto node = node_.lock()) {
      RCLCPP_WARN(node->get_logger(), "SearchLastTarget: cancel exception ignored: %s", e.what());
    }
  }
  active_goal_handle_.reset();
}

bool SearchLastTarget::worldToGrid(
  const Point & p, const nav_msgs::msg::OccupancyGrid & costmap, int & cx, int & cy)
{
  const auto & info = costmap.info;
  if (info.resolution <= 0.0f || info.width == 0 || info.height == 0) {
    return false;
  }
  cx = static_cast<int>(std::floor((p.x - info.origin.position.x) / info.resolution));
  cy = static_cast<int>(std::floor((p.y - info.origin.position.y) / info.resolution));
  return cx >= 0 && cx < static_cast<int>(info.width) && cy >= 0 &&
         cy < static_cast<int>(info.height);
}

int8_t SearchLastTarget::queryCost(const Point & p, const nav_msgs::msg::OccupancyGrid & costmap)
{
  int cx = 0;
  int cy = 0;
  if (!worldToGrid(p, costmap, cx, cy)) {
    return -1;
  }
  const size_t idx = static_cast<size_t>(cy) * costmap.info.width + static_cast<size_t>(cx);
  if (idx >= costmap.data.size()) {
    return -1;
  }
  return costmap.data[idx];
}

bool SearchLastTarget::hasLineOfSight(
  const Point & from, const Point & to, const nav_msgs::msg::OccupancyGrid & costmap,
  int los_obstacle_cost)
{
  int x0 = 0;
  int y0 = 0;
  int x1 = 0;
  int y1 = 0;
  if (!worldToGrid(from, costmap, x0, y0) || !worldToGrid(to, costmap, x1, y1)) {
    return false;
  }

  const int dx = std::abs(x1 - x0);
  const int dy = std::abs(y1 - y0);
  const int sx = (x0 < x1) ? 1 : -1;
  const int sy = (y0 < y1) ? 1 : -1;
  int err = dx - dy;

  const int end_margin_cells =
    std::max(1, static_cast<int>(std::ceil(0.25 / std::max<double>(costmap.info.resolution, 0.01))));

  int x = x0;
  int y = y0;
  const int width = static_cast<int>(costmap.info.width);
  const int height = static_cast<int>(costmap.info.height);

  while (true) {
    if (x < 0 || x >= width || y < 0 || y >= height) {
      return false;
    }
    const int rem_x = std::abs(x1 - x);
    const int rem_y = std::abs(y1 - y);
    if (std::max(rem_x, rem_y) <= end_margin_cells) {
      return true;
    }
    if (!(x == x0 && y == y0)) {
      const int8_t cost = costmap.data[static_cast<size_t>(y) * width + static_cast<size_t>(x)];
      if (cost < 0 || cost >= los_obstacle_cost) {
        return false;
      }
    }
    if (x == x1 && y == y1) {
      break;
    }
    const int e2 = 2 * err;
    if (e2 > -dy) {
      err -= dy;
      x += sx;
    }
    if (e2 < dx) {
      err += dx;
      y += sy;
    }
  }
  return true;
}

SearchLastTarget::PoseStamped SearchLastTarget::computeSearchGoal(
  const Point & last_enemy, const std::string & frame_id, bool has_robot_pose,
  const PoseStamped & robot_pose, const nav_msgs::msg::OccupancyGrid * costmap,
  const Config & cfg) const
{
  Point ideal_pt = last_enemy;
  ideal_pt.z = 0.0;

  // In fixed-anchor mode, clamp investigation target within move_radius tether circle
  if (cfg.use_fixed_anchor && cfg.move_radius > 0.0) {
    const double d_ae = dist2D(last_enemy, cfg.anchor_point);
    if (d_ae > cfg.move_radius && d_ae > 1e-4) {
      const double clamped_r = std::max(0.0, cfg.move_radius - 0.05);
      ideal_pt.x = cfg.anchor_point.x + (last_enemy.x - cfg.anchor_point.x) / d_ae * clamped_r;
      ideal_pt.y = cfg.anchor_point.y + (last_enemy.y - cfg.anchor_point.y) / d_ae * clamped_r;
      ideal_pt.z = 0.0;
    }
  }
  // 半平面围栏：敌方最后坐标越过分界线时，只探查到分界线内侧（含 margin）
  ideal_pt = cfg.fence.clampInto(ideal_pt);

  const bool has_costmap = (costmap != nullptr && !costmap->data.empty());
  auto is_feasible = [&](const Point & pt, int8_t & out_cost) -> bool {
    if (cfg.use_fixed_anchor && cfg.move_radius > 0.0) {
      if (dist2D(pt, cfg.anchor_point) > cfg.move_radius + 1e-3) {
        out_cost = -1;
        return false;
      }
    }
    if (!cfg.fence.contains(pt)) {
      out_cost = -1;
      return false;
    }
    if (!has_costmap) {
      out_cost = 0;
      return true;
    }
    out_cost = queryCost(pt, *costmap);
    return out_cost >= 0 && out_cost <= cfg.cost_threshold;
  };

  Point best_pt = ideal_pt;
  int8_t direct_cost = 0;
  if (!is_feasible(ideal_pt, direct_cost)) {
    const Point ref_robot =
      has_robot_pose ? robot_pose.pose.position : (cfg.use_fixed_anchor ? cfg.anchor_point : ideal_pt);

    bool found_los = false;
    Point best_los_pt = ideal_pt;
    double best_los_score = 1e9;

    bool found_any = false;
    Point best_any_pt = ideal_pt;
    double best_any_score = 1e9;

    const std::vector<double> radii = {0.15, 0.30, 0.45, 0.60, 0.80, 1.00, 1.25, 1.50, 1.80};
    constexpr int kSectors = 24;

    for (const double r : radii) {
      for (int i = 0; i < kSectors; ++i) {
        const double ang = static_cast<double>(i) * 2.0 * M_PI / static_cast<double>(kSectors);
        Point cand;
        cand.x = ideal_pt.x + r * std::cos(ang);
        cand.y = ideal_pt.y + r * std::sin(ang);
        cand.z = 0.0;

        int8_t c_cost = -1;
        if (!is_feasible(cand, c_cost)) {
          continue;
        }

        const bool los =
          !has_costmap || hasLineOfSight(cand, last_enemy, *costmap, cfg.los_obstacle_cost);
        const double score = 1.0 * dist2D(cand, last_enemy) + 0.15 * dist2D(cand, ref_robot) +
                             0.01 * static_cast<double>(c_cost);

        if (los && (!found_los || score < best_los_score)) {
          found_los = true;
          best_los_score = score;
          best_los_pt = cand;
        }
        if (!found_any || score < best_any_score) {
          found_any = true;
          best_any_score = score;
          best_any_pt = cand;
        }
      }
    }

    if (found_los) {
      best_pt = best_los_pt;
    } else if (found_any) {
      best_pt = best_any_pt;
    } else if (cfg.use_fixed_anchor && cfg.move_radius > 0.0) {
      // Ray fallback toward fixed anchor if boundary neighborhood is blocked
      const double d_ai = dist2D(ideal_pt, cfg.anchor_point);
      const double ux = d_ai > 1e-4 ? (ideal_pt.x - cfg.anchor_point.x) / d_ai : 1.0;
      const double uy = d_ai > 1e-4 ? (ideal_pt.y - cfg.anchor_point.y) / d_ai : 0.0;
      for (double r = d_ai; r >= 0.0; r -= 0.20) {
        Point cand;
        cand.x = cfg.anchor_point.x + ux * r;
        cand.y = cfg.anchor_point.y + uy * r;
        cand.z = 0.0;
        cand = cfg.fence.clampInto(cand);
        int8_t c_cost = -1;
        if (is_feasible(cand, c_cost)) {
          best_pt = cand;
          break;
        }
      }
    }
  }

  PoseStamped out;
  out.header.frame_id = frame_id.empty() ? "map" : frame_id;
  if (auto node = node_.lock()) {
    out.header.stamp = node->now();
  }
  out.pose.position = best_pt;
  out.pose.position.z = 0.0;

  if (dist2D(best_pt, last_enemy) > 0.10) {
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, std::atan2(last_enemy.y - best_pt.y, last_enemy.x - best_pt.x));
    out.pose.orientation = tf2::toMsg(q);
  } else if (has_robot_pose && dist2D(robot_pose.pose.position, last_enemy) > 0.10) {
    tf2::Quaternion q;
    q.setRPY(
      0.0, 0.0,
      std::atan2(
        last_enemy.y - robot_pose.pose.position.y, last_enemy.x - robot_pose.pose.position.x));
    out.pose.orientation = tf2::toMsg(q);
  } else if (has_robot_pose) {
    out.pose.orientation = robot_pose.pose.orientation;
  } else {
    out.pose.orientation.w = 1.0;
  }

  return out;
}

SearchLastTarget::PoseStamped SearchLastTarget::computeReturnGoal(
  const PoseStamped & origin_pose, const nav_msgs::msg::OccupancyGrid * costmap,
  const Config & cfg) const
{
  PoseStamped out = origin_pose;
  if (out.header.frame_id.empty()) {
    out.header.frame_id = active_frame_.empty() ? "map" : active_frame_;
  }
  if (auto node = node_.lock()) {
    out.header.stamp = node->now();
  }
  out.pose.position.z = 0.0;

  const bool has_costmap = (costmap != nullptr && !costmap->data.empty());
  if (!has_costmap) {
    return out;
  }

  const int8_t c0 = queryCost(out.pose.position, *costmap);
  if (c0 >= 0 && c0 <= cfg.cost_threshold) {
    return out;
  }

  // Snap slightly if a newly observed obstacle inflated over the latched origin cell
  const std::vector<double> radii = {0.15, 0.30, 0.50, 0.75, 1.00, 1.25};
  constexpr int kSectors = 20;
  for (const double r : radii) {
    Point best_cand = out.pose.position;
    int8_t best_cost = 127;
    bool found = false;
    for (int i = 0; i < kSectors; ++i) {
      const double ang = static_cast<double>(i) * 2.0 * M_PI / static_cast<double>(kSectors);
      Point cand;
      cand.x = origin_pose.pose.position.x + r * std::cos(ang);
      cand.y = origin_pose.pose.position.y + r * std::sin(ang);
      cand.z = 0.0;
      const int8_t c = queryCost(cand, *costmap);
      if (c >= 0 && c <= cfg.cost_threshold && (!found || c < best_cost)) {
        found = true;
        best_cost = c;
        best_cand = cand;
      }
    }
    if (found) {
      out.pose.position = best_cand;
      break;
    }
  }
  return out;
}

BT::NodeStatus SearchLastTarget::transitionAfterDwell(
  const nav_msgs::msg::OccupancyGrid * costmap, const Config & cfg)
{
  PoseStamped raw_return_pose;
  if (selectReturnPose(cfg, raw_return_pose)) {
    return_goal_pose_ = computeReturnGoal(raw_return_pose, costmap, cfg);
    const char * tag =
      (cfg.return_mode == ReturnMode::ORIGIN) ? "return_origin" : "return_loss_pose";
    if (dispatchGoal(return_goal_pose_, tag)) {
      phase_ = Phase::NAV_RETURN_ORIGIN;
      phase_start_time_ = std::chrono::steady_clock::now();
      publishMarkers(cfg, true);
      return BT::NodeStatus::RUNNING;
    }
  }

  finishAndCleanup(true, cfg);
  return BT::NodeStatus::FAILURE;
}

void SearchLastTarget::finishAndCleanup(bool clear_origin, const Config & cfg)
{
  if (active_state_) {
    active_state_->search_active = false;
    active_state_->pending_search = false;
    active_state_->consumed_loss_seq = std::max(active_state_->consumed_loss_seq, active_loss_seq_);
    active_state_->has_loss_robot_pose = false;
    if (clear_origin) {
      active_state_->has_origin_pose = false;
    }
  }
  clearMarkers(cfg);
  phase_ = Phase::IDLE;
  active_goal_handle_.reset();
  pending_result_ = false;
  goal_rejected_ = false;
}

void SearchLastTarget::appendFenceMarker(
  const std::string & frame_id, const Config & cfg, visualization_msgs::msg::MarkerArray & msg)
{
  if (!cfg.fence.enabled) {
    return;
  }
  Point center = cfg.use_fixed_anchor ? cfg.anchor_point : Point();
  if (!cfg.use_fixed_anchor) {
    center.x = cfg.fence.x0;
    center.y = cfg.fence.y0;
  }
  Point a, b;
  cfg.fence.boundarySegment(center, 2.0 * std::max(4.0, cfg.sense_radius), a, b);
  a.z = b.z = 0.06;

  visualization_msgs::msg::Marker line;
  line.header.frame_id = frame_id;
  line.ns = "fence";
  line.id = 0;
  line.type = visualization_msgs::msg::Marker::LINE_STRIP;
  line.action = visualization_msgs::msg::Marker::ADD;
  line.pose.orientation.w = 1.0;
  line.scale.x = 0.06;
  line.color.r = 1.0f;
  line.color.g = 0.1f;
  line.color.b = 0.1f;
  line.color.a = 0.9f;
  line.points.push_back(a);
  line.points.push_back(b);
  msg.markers.push_back(line);
}

void SearchLastTarget::clearMarkers(const Config & cfg)
{
  if (!cfg.visualize || !marker_pub_) {
    return;
  }
  visualization_msgs::msg::MarkerArray msg;
  visualization_msgs::msg::Marker clear_all;
  clear_all.action = visualization_msgs::msg::Marker::DELETEALL;
  msg.markers.push_back(clear_all);

  if (cfg.use_fixed_anchor) {
    visualization_msgs::msg::Marker anchor;
    anchor.header.frame_id = active_frame_;
    anchor.ns = "anchor";
    anchor.id = 0;
    anchor.type = visualization_msgs::msg::Marker::CUBE;
    anchor.action = visualization_msgs::msg::Marker::ADD;
    anchor.pose.position = cfg.anchor_point;
    anchor.pose.position.z = 0.1;
    anchor.pose.orientation.w = 1.0;
    anchor.scale.x = anchor.scale.y = anchor.scale.z = 0.28;
    anchor.color.r = 1.0f;
    anchor.color.g = 1.0f;
    anchor.color.b = 1.0f;
    anchor.color.a = 0.85f;
    msg.markers.push_back(anchor);

    if (cfg.move_radius > 0.0) {
      msg.markers.push_back(makeRingMarker(
        active_frame_, "tether_ring", 0, cfg.anchor_point, cfg.move_radius, 0.04, 0.04, 0.0f,
        0.85f, 0.95f, 0.55f));
    }
    if (cfg.sense_radius > 0.0) {
      msg.markers.push_back(makeRingMarker(
        active_frame_, "sense_ring", 0, cfg.anchor_point, cfg.sense_radius, 0.03, 0.03, 0.75f,
        0.35f, 1.0f, 0.40f));
    }
  }
  appendFenceMarker(active_frame_, cfg, msg);
  marker_pub_->publish(msg);
}

void SearchLastTarget::publishMarkers(const Config & cfg, bool force)
{
  if (!cfg.visualize || !marker_pub_ || phase_ == Phase::IDLE) {
    return;
  }

  const auto now = std::chrono::steady_clock::now();
  const double since_last = std::chrono::duration<double>(now - last_viz_time_).count();
  if (!force && since_last < 0.15) {
    return;
  }
  last_viz_time_ = now;

  visualization_msgs::msg::MarkerArray msg;
  visualization_msgs::msg::Marker clear_all;
  clear_all.action = visualization_msgs::msg::Marker::DELETEALL;
  msg.markers.push_back(clear_all);

  // 1. Fixed anchor & tether/sense rings (if configured)
  if (cfg.use_fixed_anchor) {
    visualization_msgs::msg::Marker anchor;
    anchor.header.frame_id = active_frame_;
    anchor.ns = "anchor";
    anchor.id = 0;
    anchor.type = visualization_msgs::msg::Marker::CUBE;
    anchor.action = visualization_msgs::msg::Marker::ADD;
    anchor.pose.position = cfg.anchor_point;
    anchor.pose.position.z = 0.1;
    anchor.pose.orientation.w = 1.0;
    anchor.scale.x = anchor.scale.y = anchor.scale.z = 0.28;
    anchor.color.r = 1.0f;
    anchor.color.g = 1.0f;
    anchor.color.b = 1.0f;
    anchor.color.a = 0.9f;
    msg.markers.push_back(anchor);

    if (cfg.move_radius > 0.0) {
      msg.markers.push_back(makeRingMarker(
        active_frame_, "tether_ring", 0, cfg.anchor_point, cfg.move_radius, 0.04, 0.05, 0.0f, 0.9f,
        1.0f, 0.75f));
    }
    if (cfg.sense_radius > 0.0) {
      msg.markers.push_back(makeRingMarker(
        active_frame_, "sense_ring", 0, cfg.anchor_point, cfg.sense_radius, 0.03, 0.04, 0.85f,
        0.3f, 1.0f, 0.55f));
    }
  }
  appendFenceMarker(active_frame_, cfg, msg);

  // 2. Return target marker (in --free mode: loss-of-lock pose or pursuit origin)
  PoseStamped planned_return_pose;
  if (selectReturnPose(cfg, planned_return_pose)) {
    visualization_msgs::msg::Marker origin_cube;
    origin_cube.header.frame_id = active_frame_;
    origin_cube.ns = "return_origin";
    origin_cube.id = 0;
    origin_cube.type = visualization_msgs::msg::Marker::CUBE;
    origin_cube.action = visualization_msgs::msg::Marker::ADD;
    origin_cube.pose.position = planned_return_pose.pose.position;
    origin_cube.pose.position.z = 0.12;
    origin_cube.pose.orientation.w = 1.0;
    origin_cube.scale.x = origin_cube.scale.y = origin_cube.scale.z = 0.30;
    origin_cube.color.r = 0.15f;
    origin_cube.color.g = 0.95f;
    origin_cube.color.b = 0.65f;
    origin_cube.color.a = 0.85f;
    msg.markers.push_back(origin_cube);
  }

  if (phase_ == Phase::NAV_TO_LAST_ENEMY || phase_ == Phase::DWELL_SCAN) {
    // 3. Last-known enemy ghost sphere (amber/orange)
    visualization_msgs::msg::Marker ghost;
    ghost.header.frame_id = active_frame_;
    ghost.ns = "last_enemy";
    ghost.id = 0;
    ghost.type = visualization_msgs::msg::Marker::SPHERE;
    ghost.action = visualization_msgs::msg::Marker::ADD;
    ghost.pose.position = last_enemy_point_;
    ghost.pose.position.z = 0.25;
    ghost.pose.orientation.w = 1.0;
    ghost.scale.x = ghost.scale.y = ghost.scale.z = 0.36;
    ghost.color.r = 1.0f;
    ghost.color.g = 0.65f;
    ghost.color.b = 0.0f;
    ghost.color.a = 0.85f;
    msg.markers.push_back(ghost);

    // 4. Investigation goal arrow
    visualization_msgs::msg::Marker goal_arrow;
    goal_arrow.header.frame_id = active_frame_;
    goal_arrow.ns = "search_goal";
    goal_arrow.id = 0;
    goal_arrow.type = visualization_msgs::msg::Marker::ARROW;
    goal_arrow.action = visualization_msgs::msg::Marker::ADD;
    goal_arrow.pose = search_goal_pose_.pose;
    goal_arrow.pose.position.z = 0.20;
    goal_arrow.scale.x = 0.55;
    goal_arrow.scale.y = 0.16;
    goal_arrow.scale.z = 0.16;
    goal_arrow.color.r = 1.0f;
    goal_arrow.color.g = (phase_ == Phase::DWELL_SCAN) ? 0.90f : 0.60f;
    goal_arrow.color.b = 0.10f;
    goal_arrow.color.a = 1.0f;
    msg.markers.push_back(goal_arrow);

    // 5. Line between clamped/snapped search goal and actual last enemy point
    if (dist2D(search_goal_pose_.pose.position, last_enemy_point_) > 0.08) {
      visualization_msgs::msg::Marker ray;
      ray.header.frame_id = active_frame_;
      ray.ns = "search_ray";
      ray.id = 0;
      ray.type = visualization_msgs::msg::Marker::LINE_STRIP;
      ray.action = visualization_msgs::msg::Marker::ADD;
      ray.pose.orientation.w = 1.0;
      ray.scale.x = 0.04;
      ray.color.r = 1.0f;
      ray.color.g = 0.75f;
      ray.color.b = 0.15f;
      ray.color.a = 0.85f;
      Point p0 = search_goal_pose_.pose.position;
      p0.z = 0.20;
      Point p1 = last_enemy_point_;
      p1.z = 0.20;
      ray.points.push_back(p0);
      ray.points.push_back(p1);
      msg.markers.push_back(ray);
    }

    // 6. Status label
    visualization_msgs::msg::Marker label;
    label.header.frame_id = active_frame_;
    label.ns = "search_status";
    label.id = 0;
    label.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    label.action = visualization_msgs::msg::Marker::ADD;
    label.pose.position = search_goal_pose_.pose.position;
    label.pose.position.z = 0.65;
    label.pose.orientation.w = 1.0;
    label.scale.z = 0.24;
    label.color.r = 1.0f;
    label.color.g = 0.85f;
    label.color.b = 0.20f;
    label.color.a = 0.95f;
    if (phase_ == Phase::DWELL_SCAN) {
      const double elapsed =
        std::chrono::duration<double>(now - phase_start_time_).count();
      const double rem = std::max(0.0, cfg.dwell_sec - elapsed);
      char buf[64];
      std::snprintf(buf, sizeof(buf), "SCAN_LAST_POS (%.1fs)", rem);
      label.text = buf;
    } else {
      label.text = "GOTO_LAST_ENEMY_POS";
    }
    msg.markers.push_back(label);
  } else if (phase_ == Phase::NAV_RETURN_ORIGIN) {
    visualization_msgs::msg::Marker ret_arrow;
    ret_arrow.header.frame_id = active_frame_;
    ret_arrow.ns = "return_goal";
    ret_arrow.id = 0;
    ret_arrow.type = visualization_msgs::msg::Marker::ARROW;
    ret_arrow.action = visualization_msgs::msg::Marker::ADD;
    ret_arrow.pose = return_goal_pose_.pose;
    ret_arrow.pose.position.z = 0.22;
    ret_arrow.scale.x = 0.55;
    ret_arrow.scale.y = 0.16;
    ret_arrow.scale.z = 0.16;
    ret_arrow.color.r = 0.15f;
    ret_arrow.color.g = 0.95f;
    ret_arrow.color.b = 0.65f;
    ret_arrow.color.a = 1.0f;
    msg.markers.push_back(ret_arrow);

    visualization_msgs::msg::Marker label;
    label.header.frame_id = active_frame_;
    label.ns = "search_status";
    label.id = 0;
    label.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    label.action = visualization_msgs::msg::Marker::ADD;
    label.pose.position = return_goal_pose_.pose.position;
    label.pose.position.z = 0.65;
    label.pose.orientation.w = 1.0;
    label.scale.z = 0.24;
    label.color.r = 0.20f;
    label.color.g = 1.0f;
    label.color.b = 0.75f;
    label.color.a = 0.95f;
    label.text =
      (cfg.return_mode == ReturnMode::ORIGIN) ? "RETURN_PURSUIT_ORIGIN" : "RETURN_LOSS_POS";
    msg.markers.push_back(label);
  }

  marker_pub_->publish(msg);
}

BT::NodeStatus SearchLastTarget::onStart()
{
  if (!rclcpp::ok()) {
    return BT::NodeStatus::FAILURE;
  }

  const Config cfg = readConfig();
  if (!ensureRosInterfaces(cfg)) {
    return BT::NodeStatus::FAILURE;
  }

  PursuitSharedStatePtr state;
  if (!getInput("pursuit_state", state) || !state) {
    return BT::NodeStatus::FAILURE;
  }

  if (!state->pending_search || state->loss_seq == state->consumed_loss_seq) {
    return BT::NodeStatus::FAILURE;
  }

  const auto now = std::chrono::steady_clock::now();
  const double loss_age = std::chrono::duration<double>(now - state->loss_trigger_time).count();
  if (loss_age > 1.5) {
    // Stale loss event from before an external suspension -> discard safely
    state->pending_search = false;
    state->consumed_loss_seq = state->loss_seq;
    state->has_origin_pose = false;
    return BT::NodeStatus::FAILURE;
  }

  active_state_ = state;
  active_loss_seq_ = state->loss_seq;
  state->pending_search = false;
  state->consumed_loss_seq = active_loss_seq_;
  state->search_active = true;

  last_enemy_point_ = state->last_enemy_point;
  active_frame_ = state->last_enemy_frame.empty() ? "map" : state->last_enemy_frame;

  nav_msgs::msg::OccupancyGrid costmap_storage;
  const nav_msgs::msg::OccupancyGrid * costmap_ptr = nullptr;
  if (getInput("global_costmap", costmap_storage) && !costmap_storage.data.empty()) {
    costmap_ptr = &costmap_storage;
  }

  search_goal_pose_ = computeSearchGoal(
    last_enemy_point_, active_frame_, state->has_disengage_robot_pose,
    state->disengage_robot_pose, costmap_ptr, cfg);

  callback_executor_.spin_some();

  if (dispatchGoal(search_goal_pose_, "last_known_enemy")) {
    phase_ = Phase::NAV_TO_LAST_ENEMY;
    phase_start_time_ = now;
    publishMarkers(cfg, true);
    return BT::NodeStatus::RUNNING;
  }

  // Fallback if Nav2 rejected/unreachable for search goal: try return-to-origin or yield
  return transitionAfterDwell(costmap_ptr, cfg);
}

BT::NodeStatus SearchLastTarget::onRunning()
{
  if (!rclcpp::ok()) {
    finishAndCleanup(true, readConfig());
    return BT::NodeStatus::FAILURE;
  }

  const Config cfg = readConfig();
  if (!ensureRosInterfaces(cfg)) {
    finishAndCleanup(true, cfg);
    return BT::NodeStatus::FAILURE;
  }

  callback_executor_.spin_some();

  nav_msgs::msg::OccupancyGrid costmap_storage;
  const nav_msgs::msg::OccupancyGrid * costmap_ptr = nullptr;
  if (getInput("global_costmap", costmap_storage) && !costmap_storage.data.empty()) {
    costmap_ptr = &costmap_storage;
  }

  const auto now = std::chrono::steady_clock::now();
  const double phase_elapsed = std::chrono::duration<double>(now - phase_start_time_).count();

  if (phase_ == Phase::NAV_TO_LAST_ENEMY) {
    if (pending_result_ && last_result_code_ == rclcpp_action::ResultCode::SUCCEEDED) {
      pending_result_ = false;
      if (auto node = node_.lock()) {
        RCLCPP_INFO(
          node->get_logger(),
          "SearchLastTarget: arrived at enemy's last coordinate [%.2f, %.2f] -> scanning %.1fs.",
          search_goal_pose_.pose.position.x, search_goal_pose_.pose.position.y, cfg.dwell_sec);
      }
      if (cfg.dwell_sec > 0.0) {
        phase_ = Phase::DWELL_SCAN;
        phase_start_time_ = now;
        publishMarkers(cfg, true);
        return BT::NodeStatus::RUNNING;
      }
      return transitionAfterDwell(costmap_ptr, cfg);
    }

    if (goal_rejected_ || pending_result_ || phase_elapsed > cfg.nav_timeout_sec) {
      if (!goal_rejected_ && !pending_result_) {
        cancelCurrentGoal();
      }
      pending_result_ = false;
      goal_rejected_ = false;
      if (auto node = node_.lock()) {
        RCLCPP_WARN(
          node->get_logger(),
          "SearchLastTarget: navigation to last enemy pose ended early/timed out -> returning.");
      }
      return transitionAfterDwell(costmap_ptr, cfg);
    }

    publishMarkers(cfg, false);
    return BT::NodeStatus::RUNNING;
  }

  if (phase_ == Phase::DWELL_SCAN) {
    if (phase_elapsed >= cfg.dwell_sec) {
      if (auto node = node_.lock()) {
        RCLCPP_INFO(
          node->get_logger(),
          "SearchLastTarget: %.1fs scan dwell complete without re-acquiring enemy -> returning.",
          cfg.dwell_sec);
      }
      return transitionAfterDwell(costmap_ptr, cfg);
    }

    publishMarkers(cfg, false);
    return BT::NodeStatus::RUNNING;
  }

  if (phase_ == Phase::NAV_RETURN_ORIGIN) {
    if (pending_result_ && last_result_code_ == rclcpp_action::ResultCode::SUCCEEDED) {
      pending_result_ = false;
      if (auto node = node_.lock()) {
        const char * desc =
          (cfg.return_mode == ReturnMode::ORIGIN) ? "pre-pursuit origin" : "loss-of-lock pose";
        RCLCPP_INFO(
          node->get_logger(),
          "SearchLastTarget: returned to %s [%.2f, %.2f] -> standby.", desc,
          return_goal_pose_.pose.position.x, return_goal_pose_.pose.position.y);
      }
      finishAndCleanup(true, cfg);
      return BT::NodeStatus::FAILURE;
    }

    if (goal_rejected_ || pending_result_ || phase_elapsed > cfg.nav_timeout_sec) {
      if (!goal_rejected_ && !pending_result_) {
        cancelCurrentGoal();
      }
      pending_result_ = false;
      goal_rejected_ = false;
      if (auto node = node_.lock()) {
        RCLCPP_WARN(
          node->get_logger(),
          "SearchLastTarget: return-to-origin ended early/timed out -> yielding to standby.");
      }
      finishAndCleanup(true, cfg);
      return BT::NodeStatus::FAILURE;
    }

    publishMarkers(cfg, false);
    return BT::NodeStatus::RUNNING;
  }

  finishAndCleanup(true, cfg);
  return BT::NodeStatus::FAILURE;
}

void SearchLastTarget::onHalted()
{
  const bool preempted_by_live_pursuit = (active_state_ && active_state_->pursuit_active);

  if (preempted_by_live_pursuit) {
    // Live pursuit (Child 0) already dispatched a new preempting goal on this tick:
    // do NOT cancel /navigate_to_pose and do NOT clear latched origin_pose.
    ++goal_seq_;
    callback_executor_.spin_some();
    active_goal_handle_.reset();
    active_state_->search_active = false;
    active_state_->pending_search = false;
    if (auto node = node_.lock()) {
      RCLCPP_INFO(
        node->get_logger(),
        "SearchLastTarget: enemy re-acquired -> seamlessly handing control back to live pursuit.");
    }
  } else {
    // Halted by an ancestor survival/stage gate (e.g. Low HP retreat, Death, Match stage):
    // cancel our active Nav2 goal and clear stale search/origin state.
    if (phase_ == Phase::NAV_TO_LAST_ENEMY || phase_ == Phase::NAV_RETURN_ORIGIN) {
      cancelCurrentGoal();
    } else {
      ++goal_seq_;
      callback_executor_.spin_some();
    }
    if (active_state_) {
      active_state_->resetAll();
    }
    if (auto node = node_.lock()) {
      RCLCPP_INFO(node->get_logger(), "SearchLastTarget: halted externally and cleared state.");
    }
  }

  phase_ = Phase::IDLE;
  active_goal_handle_.reset();
  pending_result_ = false;
  goal_rejected_ = false;
}

}  // namespace rm_behavior_tree

#include "behaviortree_ros2/plugins.hpp"
CreateRosNodePlugin(rm_behavior_tree::SearchLastTarget, "SearchLastTarget");
