#include "rm_behavior_tree/plugins/action/patrol_waypoints.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <mutex>
#include <sstream>

#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace rm_behavior_tree
{

namespace
{

inline double dist2D(const geometry_msgs::msg::Point & a, const geometry_msgs::msg::Point & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

std::string trimCopy(const std::string & s)
{
  size_t b = 0;
  while (b < s.size() && std::isspace(static_cast<unsigned char>(s[b]))) {
    ++b;
  }
  size_t e = s.size();
  while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1]))) {
    --e;
  }
  return s.substr(b, e - b);
}

std::string lowerCopy(std::string s)
{
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return s;
}

}  // namespace

std::shared_ptr<PatrolWaypoints::SharedTf> PatrolWaypoints::getSharedTf(
  const std::shared_ptr<rclcpp::Node> & node)
{
  static std::mutex mtx;
  static std::weak_ptr<SharedTf> weak_tf;
  std::lock_guard<std::mutex> lk(mtx);
  auto tf = weak_tf.lock();
  if (!tf && node) {
    tf = std::make_shared<SharedTf>();
    tf->buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    tf->listener = std::make_shared<tf2_ros::TransformListener>(*tf->buffer);
    weak_tf = tf;
  }
  return tf;
}

PatrolWaypoints::PatrolWaypoints(
  const std::string & name, const BT::NodeConfig & conf, const BT::RosNodeParams & params)
: BT::StatefulActionNode(name, conf),
  node_(params.nh),
  default_action_name_(
    params.default_port_value.empty() ? "navigate_to_pose" : params.default_port_value)
{
}

bool PatrolWaypoints::parsePoseToken(
  const std::string & str, PoseStamped & out_pose, bool & explicit_yaw)
{
  const std::string t = trimCopy(str);
  const std::string low = lowerCopy(t);
  if (t.empty() || low == "none" || low == "off") {
    return false;
  }

  std::vector<double> vals;
  std::stringstream ss(t);
  std::string tok;
  while (std::getline(ss, tok, ';')) {
    const std::string ct = trimCopy(tok);
    if (ct.empty()) {
      continue;
    }
    try {
      vals.push_back(std::stod(ct));
    } catch (...) {
      return false;
    }
  }

  if (vals.size() < 2) {
    return false;
  }

  out_pose = PoseStamped();
  out_pose.header.frame_id = "map";
  out_pose.pose.position.x = vals[0];
  out_pose.pose.position.y = vals[1];
  out_pose.pose.position.z = 0.0;
  out_pose.pose.orientation.w = 1.0;
  explicit_yaw = false;

  if (vals.size() >= 7) {
    out_pose.pose.position.z = vals[2];
    out_pose.pose.orientation.x = vals[3];
    out_pose.pose.orientation.y = vals[4];
    out_pose.pose.orientation.z = vals[5];
    out_pose.pose.orientation.w = vals[6];
    explicit_yaw = true;
  } else if (vals.size() == 3) {
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, vals[2]);
    out_pose.pose.orientation = tf2::toMsg(q);
    explicit_yaw = true;
  }

  return true;
}

std::vector<PatrolWaypoints::PoseStamped> PatrolWaypoints::parseWaypoints(
  const std::string & str, bool loop)
{
  std::vector<PoseStamped> out;
  std::vector<bool> explicit_yaws;

  std::stringstream ss(str);
  std::string seg;
  while (std::getline(ss, seg, '|')) {
    PoseStamped p;
    bool has_yaw = false;
    if (parsePoseToken(seg, p, has_yaw)) {
      out.push_back(p);
      explicit_yaws.push_back(has_yaw);
    }
  }

  // For waypoints without explicit yaw, orient along segment toward the next waypoint
  for (size_t i = 0; i < out.size(); ++i) {
    if (explicit_yaws[i] || out.size() < 2) {
      continue;
    }
    const size_t next_i = (i + 1 < out.size()) ? (i + 1) : (loop ? 0 : i);
    if (next_i != i) {
      const double dx = out[next_i].pose.position.x - out[i].pose.position.x;
      const double dy = out[next_i].pose.position.y - out[i].pose.position.y;
      if (std::hypot(dx, dy) > 1e-3) {
        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, std::atan2(dy, dx));
        out[i].pose.orientation = tf2::toMsg(q);
      }
    }
  }

  return out;
}

PatrolWaypoints::Config PatrolWaypoints::readConfig() const
{
  Config cfg;
  cfg.action_name = default_action_name_;

  getInput("loop", cfg.loop);
  getInput("entry_tolerance", cfg.entry_tolerance);
  getInput("dwell_sec", cfg.dwell_sec);
  getInput("switch_dist", cfg.switch_dist);
  getInput("nav_timeout_sec", cfg.nav_timeout_sec);
  getInput("robot_base_frame", cfg.robot_base_frame);
  getInput("visualize", cfg.visualize);

  std::string action_name;
  if (getInput("action_name", action_name) && !action_name.empty()) {
    cfg.action_name = action_name;
  }
  std::string topic_name;
  if (getInput("topic_name", topic_name) && !topic_name.empty()) {
    cfg.topic_name = topic_name;
  }

  std::string entry_str;
  if (getInput("entry_pose", entry_str)) {
    bool dummy_yaw = false;
    cfg.has_entry = parsePoseToken(entry_str, cfg.entry_pose, dummy_yaw);
  }

  std::string wps_str;
  if (getInput("waypoints", wps_str)) {
    cfg.waypoints = parseWaypoints(wps_str, cfg.loop);
  }

  cfg.entry_tolerance = std::max(0.0, cfg.entry_tolerance);
  cfg.dwell_sec = std::max(0.0, cfg.dwell_sec);
  cfg.switch_dist = std::max(0.0, cfg.switch_dist);
  cfg.nav_timeout_sec = std::max(2.0, cfg.nav_timeout_sec);
  return cfg;
}

bool PatrolWaypoints::ensureRosInterfaces(const Config & cfg)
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

  if (!shared_tf_) {
    shared_tf_ = getSharedTf(node);
  }
  return true;
}

bool PatrolWaypoints::lookupRobotPose(
  const std::string & preferred_base_frame, Point & out_pos) const
{
  if (!shared_tf_ || !shared_tf_->buffer) {
    return false;
  }

  const std::vector<std::string> candidates = {
    preferred_base_frame, "base_footprint", "chassis", "base_link"};
  for (const auto & frame : candidates) {
    if (frame.empty()) {
      continue;
    }
    try {
      const auto t = shared_tf_->buffer->lookupTransform("map", frame, tf2::TimePointZero);
      out_pos.x = t.transform.translation.x;
      out_pos.y = t.transform.translation.y;
      out_pos.z = 0.0;
      return true;
    } catch (...) {
    }
  }
  return false;
}

size_t PatrolWaypoints::chooseNearestWaypoint(
  const std::vector<PoseStamped> & wps, const Point & pos) const
{
  size_t best_idx = 0;
  double best_dist = std::numeric_limits<double>::max();
  for (size_t i = 0; i < wps.size(); ++i) {
    const double d = dist2D(wps[i].pose.position, pos);
    if (d < best_dist) {
      best_dist = d;
      best_idx = i;
    }
  }
  return best_idx;
}

bool PatrolWaypoints::dispatchGoal(const PoseStamped & goal_pose, const char * tag)
{
  auto node = node_.lock();
  if (!node || !action_client_) {
    return false;
  }

  last_dispatch_attempt_ = std::chrono::steady_clock::now();

  if (!action_client_->action_server_is_ready()) {
    if (!action_client_->wait_for_action_server(std::chrono::milliseconds(50))) {
      RCLCPP_WARN_THROTTLE(
        node->get_logger(), *node->get_clock(), 2000,
        "PatrolWaypoints: action server '%s' is not ready.", current_action_name_.c_str());
      goal_dispatched_ = false;
      return false;
    }
  }

  const uint64_t seq = ++goal_seq_;
  goal_dispatched_ = true;
  pending_result_ = false;
  goal_rejected_ = false;
  last_result_code_ = rclcpp_action::ResultCode::UNKNOWN;
  active_goal_handle_.reset();
  current_goal_pose_ = goal_pose;
  phase_start_time_ = std::chrono::steady_clock::now();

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
        RCLCPP_WARN(n->get_logger(), "PatrolWaypoints: goal rejected by Nav2.");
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
    node->get_logger(), "PatrolWaypoints: dispatching %s goal [%.2f, %.2f] (seq=%lu)", tag,
    goal_msg.pose.pose.position.x, goal_msg.pose.pose.position.y, seq);
  return true;
}

void PatrolWaypoints::cancelCurrentGoal()
{
  ++goal_seq_;
  callback_executor_.spin_some();
  if (action_client_ && active_goal_handle_) {
    try {
      action_client_->async_cancel_goal(active_goal_handle_);
    } catch (const std::exception & e) {
      if (auto n = node_.lock()) {
        RCLCPP_WARN(n->get_logger(), "PatrolWaypoints: cancel failed: %s", e.what());
      }
    }
  }
  active_goal_handle_.reset();
  goal_dispatched_ = false;
  pending_result_ = false;
  goal_rejected_ = false;
}

void PatrolWaypoints::publishMarkers(const Config & cfg, bool active, bool force)
{
  if (!cfg.visualize || !marker_pub_) {
    return;
  }

  const auto now = std::chrono::steady_clock::now();
  const double since_last = std::chrono::duration<double>(now - last_viz_time_).count();
  if (!force && since_last < 0.4) {
    return;
  }
  last_viz_time_ = now;

  visualization_msgs::msg::MarkerArray msg;
  visualization_msgs::msg::Marker clear_all;
  clear_all.action = visualization_msgs::msg::Marker::DELETEALL;
  msg.markers.push_back(clear_all);

  if (cfg.waypoints.size() >= 2) {
    // 1. Bright green patrol loop outline
    visualization_msgs::msg::Marker loop_line;
    loop_line.header.frame_id = "map";
    loop_line.ns = "patrol_loop";
    loop_line.id = 0;
    loop_line.type = visualization_msgs::msg::Marker::LINE_STRIP;
    loop_line.action = visualization_msgs::msg::Marker::ADD;
    loop_line.pose.orientation.w = 1.0;
    loop_line.scale.x = 0.07;
    loop_line.color.r = 0.05f;
    loop_line.color.g = 0.95f;
    loop_line.color.b = 0.15f;
    loop_line.color.a = active ? 0.95f : 0.45f;
    for (const auto & wp : cfg.waypoints) {
      Point p = wp.pose.position;
      p.z = 0.06;
      loop_line.points.push_back(p);
    }
    if (cfg.loop) {
      Point p0 = cfg.waypoints.front().pose.position;
      p0.z = 0.06;
      loop_line.points.push_back(p0);
    }
    msg.markers.push_back(loop_line);
  }

  // 2. Corner waypoint spheres
  for (size_t i = 0; i < cfg.waypoints.size(); ++i) {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = "map";
    m.ns = "patrol_waypoints";
    m.id = static_cast<int>(i);
    m.type = visualization_msgs::msg::Marker::SPHERE;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.position = cfg.waypoints[i].pose.position;
    m.pose.position.z = 0.10;
    m.pose.orientation.w = 1.0;
    const bool is_cur = active && phase_ == Phase::NAV_PATROL && i == wp_idx_;
    m.scale.x = m.scale.y = m.scale.z = is_cur ? 0.24 : 0.15;
    m.color.r = is_cur ? 0.95f : 0.10f;
    m.color.g = 1.0f;
    m.color.b = is_cur ? 0.15f : 0.20f;
    m.color.a = active ? 0.95f : 0.45f;
    msg.markers.push_back(m);
  }

  // 3. Active patrol target arrow
  if (active && (phase_ == Phase::NAV_ENTRY || phase_ == Phase::NAV_PATROL)) {
    visualization_msgs::msg::Marker arrow;
    arrow.header.frame_id = "map";
    arrow.ns = "patrol_active_goal";
    arrow.id = 0;
    arrow.type = visualization_msgs::msg::Marker::ARROW;
    arrow.action = visualization_msgs::msg::Marker::ADD;
    arrow.pose = current_goal_pose_.pose;
    arrow.pose.position.z = 0.18;
    arrow.scale.x = 0.45;
    arrow.scale.y = 0.13;
    arrow.scale.z = 0.13;
    arrow.color.r = 0.15f;
    arrow.color.g = 1.0f;
    arrow.color.b = 0.25f;
    arrow.color.a = 0.95f;
    msg.markers.push_back(arrow);
  }

  marker_pub_->publish(msg);
}

BT::NodeStatus PatrolWaypoints::onStart()
{
  active_cfg_ = readConfig();
  if (!active_cfg_.has_entry && active_cfg_.waypoints.empty()) {
    return BT::NodeStatus::FAILURE;
  }
  if (!ensureRosInterfaces(active_cfg_)) {
    return BT::NodeStatus::FAILURE;
  }

  premature_retry_count_ = 0;
  Point robot_pos;
  const bool has_robot = lookupRobotPose(active_cfg_.robot_base_frame, robot_pos);

  const bool need_entry =
    active_cfg_.has_entry &&
    (!has_robot || dist2D(robot_pos, active_cfg_.entry_pose.pose.position) > active_cfg_.entry_tolerance);

  if (need_entry) {
    phase_ = Phase::NAV_ENTRY;
    dispatchGoal(active_cfg_.entry_pose, "patrol_entry");
  } else if (!active_cfg_.waypoints.empty()) {
    phase_ = Phase::NAV_PATROL;
    wp_idx_ = has_robot ? chooseNearestWaypoint(active_cfg_.waypoints, robot_pos) : 0;
    dispatchGoal(active_cfg_.waypoints[wp_idx_], "patrol_wp");
  } else {
    phase_ = Phase::NAV_ENTRY;
    dispatchGoal(active_cfg_.entry_pose, "patrol_entry");
  }

  publishMarkers(active_cfg_, true, true);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus PatrolWaypoints::onRunning()
{
  callback_executor_.spin_some();
  const auto now = std::chrono::steady_clock::now();

  Point robot_pos;
  const bool has_robot = lookupRobotPose(active_cfg_.robot_base_frame, robot_pos);

  auto advance_patrol_wp = [&]() -> BT::NodeStatus {
    if (active_cfg_.waypoints.empty()) {
      return BT::NodeStatus::SUCCESS;
    }
    if (wp_idx_ + 1 < active_cfg_.waypoints.size()) {
      ++wp_idx_;
    } else if (active_cfg_.loop) {
      wp_idx_ = 0;
    } else {
      phase_ = Phase::IDLE;
      publishMarkers(active_cfg_, false, true);
      return BT::NodeStatus::SUCCESS;
    }
    premature_retry_count_ = 0;
    phase_ = Phase::NAV_PATROL;
    dispatchGoal(active_cfg_.waypoints[wp_idx_], "patrol_wp");
    publishMarkers(active_cfg_, true, true);
    return BT::NodeStatus::RUNNING;
  };

  if (phase_ == Phase::RETRY_WAIT) {
    if (std::chrono::duration<double>(now - phase_start_time_).count() >= 0.35) {
      phase_ = retry_target_phase_;
      premature_retry_count_ = 0;
      if (phase_ == Phase::NAV_ENTRY) {
        dispatchGoal(active_cfg_.entry_pose, "patrol_entry");
      } else if (!active_cfg_.waypoints.empty()) {
        dispatchGoal(active_cfg_.waypoints[wp_idx_], "patrol_wp");
      }
      publishMarkers(active_cfg_, true, true);
    }
    return BT::NodeStatus::RUNNING;
  }

  if (phase_ == Phase::DWELL) {
    if (std::chrono::duration<double>(now - phase_start_time_).count() >= active_cfg_.dwell_sec) {
      return advance_patrol_wp();
    }
    publishMarkers(active_cfg_, true, false);
    return BT::NodeStatus::RUNNING;
  }

  if (!goal_dispatched_) {
    if (std::chrono::duration<double>(now - last_dispatch_attempt_).count() >= 0.5) {
      if (phase_ == Phase::NAV_ENTRY) {
        dispatchGoal(active_cfg_.entry_pose, "patrol_entry");
      } else if (phase_ == Phase::NAV_PATROL && !active_cfg_.waypoints.empty()) {
        dispatchGoal(active_cfg_.waypoints[wp_idx_], "patrol_wp");
      }
    }
    publishMarkers(active_cfg_, true, false);
    return BT::NodeStatus::RUNNING;
  }

  const double leg_elapsed = std::chrono::duration<double>(now - phase_start_time_).count();

  if (phase_ == Phase::NAV_ENTRY) {
    if (goal_rejected_) {
      goal_rejected_ = false;
      retry_target_phase_ = Phase::NAV_ENTRY;
      phase_ = Phase::RETRY_WAIT;
      phase_start_time_ = now;
      return BT::NodeStatus::RUNNING;
    }

    if (pending_result_) {
      pending_result_ = false;
      if (last_result_code_ == rclcpp_action::ResultCode::SUCCEEDED) {
        // Guard against stale-path premature SUCCEEDED right after preemption
        if (
          has_robot && premature_retry_count_ < 2 && leg_elapsed < 0.8 &&
          dist2D(robot_pos, active_cfg_.entry_pose.pose.position) > 0.50)
        {
          ++premature_retry_count_;
          dispatchGoal(active_cfg_.entry_pose, "patrol_entry_retry");
          return BT::NodeStatus::RUNNING;
        }
        if (active_cfg_.waypoints.empty()) {
          phase_ = Phase::IDLE;
          publishMarkers(active_cfg_, false, true);
          return BT::NodeStatus::SUCCESS;
        }
        premature_retry_count_ = 0;
        phase_ = Phase::NAV_PATROL;
        wp_idx_ = has_robot ? chooseNearestWaypoint(active_cfg_.waypoints, robot_pos) : 0;
        dispatchGoal(active_cfg_.waypoints[wp_idx_], "patrol_wp");
        publishMarkers(active_cfg_, true, true);
        return BT::NodeStatus::RUNNING;
      }

      // Entry leg aborted/canceled -> brief backoff & retry
      retry_target_phase_ = Phase::NAV_ENTRY;
      phase_ = Phase::RETRY_WAIT;
      phase_start_time_ = now;
      return BT::NodeStatus::RUNNING;
    }

    if (leg_elapsed > active_cfg_.nav_timeout_sec) {
      cancelCurrentGoal();
      dispatchGoal(active_cfg_.entry_pose, "patrol_entry_timeout_retry");
    }

    publishMarkers(active_cfg_, true, false);
    return BT::NodeStatus::RUNNING;
  }

  if (phase_ == Phase::NAV_PATROL) {
    // Optional smooth corner early-advance via TF distance
    if (
      active_cfg_.switch_dist > 0.0 && active_cfg_.dwell_sec <= 0.0 && has_robot &&
      leg_elapsed >= 0.45 &&
      dist2D(robot_pos, active_cfg_.waypoints[wp_idx_].pose.position) <= active_cfg_.switch_dist)
    {
      return advance_patrol_wp();
    }

    if (goal_rejected_) {
      goal_rejected_ = false;
      if (active_cfg_.waypoints.size() > 1) {
        wp_idx_ = (wp_idx_ + 1) % active_cfg_.waypoints.size();
      }
      retry_target_phase_ = Phase::NAV_PATROL;
      phase_ = Phase::RETRY_WAIT;
      phase_start_time_ = now;
      return BT::NodeStatus::RUNNING;
    }

    if (pending_result_) {
      pending_result_ = false;
      if (last_result_code_ == rclcpp_action::ResultCode::SUCCEEDED) {
        if (
          has_robot && premature_retry_count_ < 2 && leg_elapsed < 0.8 &&
          dist2D(robot_pos, active_cfg_.waypoints[wp_idx_].pose.position) > 0.45)
        {
          ++premature_retry_count_;
          dispatchGoal(active_cfg_.waypoints[wp_idx_], "patrol_wp_retry");
          return BT::NodeStatus::RUNNING;
        }
        if (active_cfg_.dwell_sec > 0.0) {
          phase_ = Phase::DWELL;
          phase_start_time_ = now;
          return BT::NodeStatus::RUNNING;
        }
        return advance_patrol_wp();
      }

      // Blocked corner -> skip to next waypoint after short backoff
      if (active_cfg_.waypoints.size() > 1) {
        wp_idx_ = (wp_idx_ + 1) % active_cfg_.waypoints.size();
      }
      retry_target_phase_ = Phase::NAV_PATROL;
      phase_ = Phase::RETRY_WAIT;
      phase_start_time_ = now;
      return BT::NodeStatus::RUNNING;
    }

    if (leg_elapsed > active_cfg_.nav_timeout_sec) {
      cancelCurrentGoal();
      return advance_patrol_wp();
    }

    publishMarkers(active_cfg_, true, false);
    return BT::NodeStatus::RUNNING;
  }

  return BT::NodeStatus::RUNNING;
}

void PatrolWaypoints::onHalted()
{
  cancelCurrentGoal();
  phase_ = Phase::IDLE;
  publishMarkers(active_cfg_, false, true);
}

}  // namespace rm_behavior_tree

#include "behaviortree_ros2/plugins.hpp"
CreateRosNodePlugin(rm_behavior_tree::PatrolWaypoints, "PatrolWaypoints");
