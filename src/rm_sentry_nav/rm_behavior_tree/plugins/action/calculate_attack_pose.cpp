// Copyright 2025 Lihan Chen
// Enhanced for RM 2027 Sentry: tethered guard pursuit, concentric multi-ring costmap sampling,
// ray-fallback, Bresenham LOS check, visual dropout tolerance, ignore-ID filter, and deadband.

#include "rm_behavior_tree/plugins/action/calculate_attack_pose.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <sstream>

#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "visualization_msgs/msg/marker.hpp"

namespace rm_behavior_tree
{

namespace
{

double dist2D(const Point & a, const Point & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

std::string trim(const std::string & s)
{
  const auto first = s.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return "";
  }
  const auto last = s.find_last_not_of(" \t\r\n");
  return s.substr(first, last - first + 1);
}

visualization_msgs::msg::Marker makeCircleMarker(
  const std::string & frame_id, const std::string & ns, int id, const Point & center,
  double radius, double z, double width, float r, float g, float b, float a)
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
    Point pt;
    pt.x = center.x + radius * std::cos(ang);
    pt.y = center.y + radius * std::sin(ang);
    pt.z = z;
    m.points.push_back(pt);
  }
  return m;
}

}  // namespace

std::shared_ptr<CalculateAttackPoseAction::SharedTf> CalculateAttackPoseAction::getSharedTf(
  const std::shared_ptr<rclcpp::Node> & node)
{
  static std::mutex tf_mutex;
  static std::weak_ptr<SharedTf> weak_tf;

  std::lock_guard<std::mutex> lock(tf_mutex);
  auto shared = weak_tf.lock();
  if (!shared) {
    shared = std::make_shared<SharedTf>();
    shared->buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    shared->listener = std::make_shared<tf2_ros::TransformListener>(*shared->buffer);
    weak_tf = shared;
  }
  return shared;
}

CalculateAttackPoseAction::CalculateAttackPoseAction(
  const std::string & instance_name, const BT::NodeConfig & conf,
  const BT::RosNodeParams & params)
: BT::ConditionNode(instance_name, conf),
  node_(params.nh),
  shared_state_(std::make_shared<PursuitSharedState>())
{
  shared_tf_ = getSharedTf(node_);

  std::string topic_name = params.default_port_value;
  std::string port_topic;
  if (getInput("topic_name", port_topic) && !port_topic.empty()) {
    topic_name = port_topic;
  }
  if (topic_name.empty()) {
    topic_name = "calculate_attack_pose";
  }

  marker_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(topic_name, 5);
}

BT::PortsList CalculateAttackPoseAction::providedPorts()
{
  return {
    BT::InputPort<std::string>(
      "topic_name", "calculate_attack_pose", "MarkerArray visualization topic"),
    BT::InputPort<nav_msgs::msg::OccupancyGrid>(
      "message", "{global_costmap}", "GlobalCostmap port on blackboard"),
    BT::InputPort<rm_interfaces::msg::Target>(
      "tracker_port", "{tracker_target}", "Enemy target port on blackboard"),
    BT::InputPort<std::string>(
      "anchor_pose", "",
      "Optional guard anchor (`x;y`, `x;y;z;qx;qy;qz;qw`, `self` for robot-centered dynamic "
      "tether, or empty/`none` to disable tether)"),
    BT::InputPort<double>(
      "sense_radius", 6.0, "Guard alert radius around anchor (m). <=0 disables limit"),
    BT::InputPort<double>(
      "move_radius", 3.5, "Max tether radius around anchor for attack points (m). <=0 disables"),
    BT::InputPort<double>("attack_radius", 2.0, "Preferred engagement radius around enemy (m)"),
    BT::InputPort<double>("min_attack_radius", 1.2, "Minimum stand-off radius from enemy (m)"),
    BT::InputPort<double>("max_attack_radius", 4.0, "Maximum ripple search radius around enemy (m)"),
    BT::InputPort<double>("radius_step", 0.4, "Concentric ring step size (m)"),
    BT::InputPort<int>("num_sectors", 36, "Number of angular samples per ring"),
    BT::InputPort<int>("cost_threshold", 50, "Max OccupancyGrid cost [0..100] for valid stand pose"),
    BT::InputPort<bool>("check_los", true, "Require unobstructed line-of-sight to enemy if possible"),
    BT::InputPort<int>(
      "los_obstacle_cost", 100, "OccupancyGrid cost threshold treated as LOS-blocking wall"),
    BT::InputPort<double>(
      "lost_timeout_sec", 1.0, "Seconds to hold last enemy position during brief tracking dropout"),
    BT::InputPort<double>(
      "update_deadband", 0.3, "Minimum shift (m) before updating previously selected attack pose"),
    BT::InputPort<std::string>(
      "ignore_ids", "", "Semicolon-separated target IDs to ignore (e.g. `2;outpost;base`)"),
    BT::InputPort<std::string>(
      "robot_base_frame", "base_footprint",
      "Robot base TF frame (auto-falls back to chassis/base_link)"),
    BT::InputPort<double>("transform_tolerance", 0.5, "TF transform timeout (s)"),
    BT::InputPort<bool>("visualize", true, "Publish RViz MarkerArray visualization"),
    BT::InputPort<std::string>(
      "fence_half_plane", "",
      "Optional half-plane fence `x0;y0;nx;ny[;margin]` (normal points to allowed side). "
      "Attack stand points never cross it. Empty/`none` disables"),
    BT::OutputPort<PoseStamped>(
      "goal", "{attack_pose}", "Computed pursuit PoseStamped sent to Nav2"),
    BT::OutputPort<PursuitSharedStatePtr>(
      "pursuit_state", "{pursuit_state}",
      "Shared pursuit state passed to SearchLastTarget upon target loss"),
  };
}

bool CalculateAttackPoseAction::isSelfAnchorKeyword(const std::string & str)
{
  std::string lowered = trim(str);
  std::transform(lowered.begin(), lowered.end(), lowered.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return lowered == "self" || lowered == "robot" || lowered == "current";
}

bool CalculateAttackPoseAction::isNoneAnchorKeyword(const std::string & str)
{
  std::string lowered = trim(str);
  std::transform(lowered.begin(), lowered.end(), lowered.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return lowered.empty() || lowered == "none" || lowered == "free" || lowered == "off";
}

bool CalculateAttackPoseAction::parseAnchorString(const std::string & str, Point & out_point)
{
  const std::string cleaned = trim(str);
  if (cleaned.empty()) {
    return false;
  }

  std::vector<double> vals;
  std::stringstream ss(cleaned);
  std::string item;
  while (std::getline(ss, item, ';')) {
    const std::string token = trim(item);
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

std::unordered_set<std::string> CalculateAttackPoseAction::parseIgnoreIds(const std::string & str)
{
  std::unordered_set<std::string> result;
  std::stringstream ss(str);
  std::string item;
  while (std::getline(ss, item, ';')) {
    const std::string token = trim(item);
    if (!token.empty()) {
      result.insert(token);
    }
  }
  return result;
}

CalculateAttackPoseAction::Config CalculateAttackPoseAction::readConfig() const
{
  Config cfg;
  std::string anchor_str;
  if (getInput("anchor_pose", anchor_str)) {
    if (isSelfAnchorKeyword(anchor_str)) {
      cfg.use_anchor = true;
      cfg.anchor_is_self = true;
    } else if (isNoneAnchorKeyword(anchor_str)) {
      cfg.use_anchor = false;
      cfg.anchor_is_self = false;
    } else {
      cfg.use_anchor = parseAnchorString(anchor_str, cfg.anchor_point);
      cfg.anchor_is_self = false;
    }
  }
  getInput("sense_radius", cfg.sense_radius);
  getInput("move_radius", cfg.move_radius);
  getInput("attack_radius", cfg.attack_radius);
  getInput("min_attack_radius", cfg.min_attack_radius);
  getInput("max_attack_radius", cfg.max_attack_radius);
  getInput("radius_step", cfg.radius_step);
  getInput("num_sectors", cfg.num_sectors);
  getInput("cost_threshold", cfg.cost_threshold);
  getInput("check_los", cfg.check_los);
  getInput("los_obstacle_cost", cfg.los_obstacle_cost);
  getInput("lost_timeout_sec", cfg.lost_timeout_sec);
  getInput("update_deadband", cfg.update_deadband);
  getInput("robot_base_frame", cfg.robot_base_frame);
  getInput("transform_tolerance", cfg.transform_tolerance);
  getInput("visualize", cfg.visualize);

  std::string ignore_str;
  if (getInput("ignore_ids", ignore_str)) {
    cfg.ignore_ids = parseIgnoreIds(ignore_str);
  }
  std::string fence_str;
  if (getInput("fence_half_plane", fence_str)) {
    cfg.fence = HalfPlaneFence::parse(fence_str);
  }

  cfg.num_sectors = std::max(8, cfg.num_sectors);
  cfg.radius_step = std::max(0.1, cfg.radius_step);
  cfg.min_attack_radius = std::max(0.4, cfg.min_attack_radius);
  cfg.max_attack_radius = std::max(cfg.min_attack_radius, cfg.max_attack_radius);
  cfg.attack_radius = std::clamp(cfg.attack_radius, cfg.min_attack_radius, cfg.max_attack_radius);
  return cfg;
}

bool CalculateAttackPoseAction::lookupRobotPose(
  const std::string & global_frame, const std::string & preferred_base_frame,
  PoseStamped & robot_pose) const
{
  const std::vector<std::string> frames = {
    preferred_base_frame,
    "base_footprint",
    "chassis",
    "base_link",
  };

  for (const auto & frame : frames) {
    if (frame.empty()) {
      continue;
    }
    try {
      const auto tf =
        shared_tf_->buffer->lookupTransform(global_frame, frame, tf2::TimePointZero);
      robot_pose.header = tf.header;
      robot_pose.pose.position.x = tf.transform.translation.x;
      robot_pose.pose.position.y = tf.transform.translation.y;
      robot_pose.pose.position.z = tf.transform.translation.z;
      robot_pose.pose.orientation = tf.transform.rotation;
      return true;
    } catch (const tf2::TransformException &) {
      continue;
    }
  }
  return false;
}

bool CalculateAttackPoseAction::transformEnemyPoint(
  const PointStamped & input_point, const std::string & target_frame, double transform_timeout,
  PointStamped & transformed_point) const
{
  if (input_point.header.frame_id.empty() || input_point.header.frame_id == target_frame) {
    transformed_point = input_point;
    transformed_point.header.frame_id = target_frame;
    return true;
  }

  try {
    transformed_point = shared_tf_->buffer->transform(
      input_point, target_frame, tf2::durationFromSec(transform_timeout));
    return true;
  } catch (const tf2::TransformException &) {
    // Fallback to latest available transform to survive mild sim/wall clock skew
    try {
      PointStamped latest_pt = input_point;
      latest_pt.header.stamp = rclcpp::Time(0, 0, node_->get_clock()->get_clock_type());
      transformed_point = shared_tf_->buffer->transform(
        latest_pt, target_frame, tf2::durationFromSec(transform_timeout));
      return true;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 2000,
        "CalculateAttackPose: failed to transform enemy from '%s' to '%s': %s",
        input_point.header.frame_id.c_str(), target_frame.c_str(), ex.what());
      return false;
    }
  }
}

bool CalculateAttackPoseAction::worldToGrid(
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

int8_t CalculateAttackPoseAction::queryCost(
  const Point & p, const nav_msgs::msg::OccupancyGrid & costmap)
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

bool CalculateAttackPoseAction::isPointFeasible(
  const Point & p, const nav_msgs::msg::OccupancyGrid & costmap, const Config & cfg,
  int8_t & out_cost)
{
  if (cfg.use_anchor && cfg.move_radius > 0.0) {
    if (dist2D(p, cfg.anchor_point) > cfg.move_radius) {
      out_cost = -1;
      return false;
    }
  }
  if (!cfg.fence.contains(p)) {
    out_cost = -1;
    return false;
  }
  out_cost = queryCost(p, costmap);
  return out_cost >= 0 && out_cost <= cfg.cost_threshold;
}

bool CalculateAttackPoseAction::hasLineOfSight(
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

  // Ignore a small 0.25m buffer around the enemy's center so enemies hugging a wall stay shootable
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

std::vector<double> CalculateAttackPoseAction::buildSearchRadii(const Config & cfg) const
{
  std::vector<double> radii;
  radii.push_back(cfg.attack_radius);

  constexpr int kMaxRings = 10;
  for (int k = 1; k <= kMaxRings && static_cast<int>(radii.size()) < kMaxRings; ++k) {
    const double r_out = cfg.attack_radius + k * cfg.radius_step;
    if (r_out <= cfg.max_attack_radius + 1e-6) {
      radii.push_back(std::min(r_out, cfg.max_attack_radius));
    }
    if (static_cast<int>(radii.size()) >= kMaxRings) {
      break;
    }
    const double r_in = cfg.attack_radius - k * cfg.radius_step;
    if (r_in >= cfg.min_attack_radius - 1e-6) {
      radii.push_back(std::max(r_in, cfg.min_attack_radius));
    }
  }
  return radii;
}

bool CalculateAttackPoseAction::searchMultiRingAroundEnemy(
  const Point & enemy, const Point & robot, const nav_msgs::msg::OccupancyGrid & costmap,
  const Config & cfg, std::vector<CandidateEval> & out_evals, CandidateEval & out_best) const
{
  const auto radii = buildSearchRadii(cfg);
  out_evals.clear();
  out_evals.reserve(radii.size() * static_cast<size_t>(cfg.num_sectors));

  bool found_los = false;
  CandidateEval best_los;
  bool found_any = false;
  CandidateEval best_any;

  for (const double r : radii) {
    for (int i = 0; i < cfg.num_sectors; ++i) {
      const double angle = static_cast<double>(i) * 2.0 * M_PI / static_cast<double>(cfg.num_sectors);
      CandidateEval ev;
      ev.point.x = enemy.x + r * std::cos(angle);
      ev.point.y = enemy.y + r * std::sin(angle);
      ev.point.z = 0.0;

      ev.feasible = isPointFeasible(ev.point, costmap, cfg, ev.cost);
      if (ev.feasible) {
        ev.has_los = !cfg.check_los ||
                     hasLineOfSight(ev.point, enemy, costmap, cfg.los_obstacle_cost);
        const double d_robot = dist2D(ev.point, robot);
        const double d_enemy = dist2D(ev.point, enemy);
        // Prioritize closing in to ideal attack_radius while breaking ties by robot distance & cost
        ev.score = 0.35 * d_robot + 1.5 * std::abs(d_enemy - cfg.attack_radius) +
                   0.02 * static_cast<double>(ev.cost);

        if (ev.has_los && (!found_los || ev.score < best_los.score)) {
          found_los = true;
          best_los = ev;
        }
        if (!found_any || ev.score < best_any.score) {
          found_any = true;
          best_any = ev;
        }
      }

      // Store primary ring and feasible samples from outer rings for clean RViz visualization
      if (std::abs(r - cfg.attack_radius) < 1e-6 || ev.feasible) {
        out_evals.push_back(ev);
      }
    }
  }

  if (found_los) {
    out_best = best_los;
    return true;
  }
  if (found_any) {
    out_best = best_any;
    return true;
  }
  return false;
}

bool CalculateAttackPoseAction::searchTetherFallback(
  const Point & enemy, const Point & robot, const nav_msgs::msg::OccupancyGrid & costmap,
  const Config & cfg, std::vector<CandidateEval> & out_evals, CandidateEval & out_best) const
{
  if (!cfg.use_anchor || cfg.move_radius <= 0.0) {
    return false;
  }

  const double dx = enemy.x - cfg.anchor_point.x;
  const double dy = enemy.y - cfg.anchor_point.y;
  const double dist_anchor_enemy = std::hypot(dx, dy);
  const double ux = dist_anchor_enemy > 1e-4 ? dx / dist_anchor_enemy : 1.0;
  const double uy = dist_anchor_enemy > 1e-4 ? dy / dist_anchor_enemy : 0.0;

  // Step 1: Project enemy onto safe tether boundary and run local concentric ripple search
  const double proj_r = std::min(dist_anchor_enemy, std::max(0.0, cfg.move_radius - 0.15));
  Point proj;
  proj.x = cfg.anchor_point.x + ux * proj_r;
  proj.y = cfg.anchor_point.y + uy * proj_r;
  proj.z = 0.0;
  // 半平面围栏：投影点越界时沿法向拉回己方一侧，保证就近在分界线内侧寻找站位
  proj = cfg.fence.clampInto(proj);

  bool found_los = false;
  CandidateEval best_los;
  bool found_any = false;
  CandidateEval best_any;

  const std::vector<double> local_radii = {0.0, 0.35, 0.70, 1.05, 1.40, 1.80};
  constexpr int kLocalSectors = 24;

  for (const double r : local_radii) {
    const int n = (r == 0.0) ? 1 : kLocalSectors;
    for (int i = 0; i < n; ++i) {
      const double ang = static_cast<double>(i) * 2.0 * M_PI / static_cast<double>(n);
      CandidateEval ev;
      ev.point.x = proj.x + r * std::cos(ang);
      ev.point.y = proj.y + r * std::sin(ang);
      ev.point.z = 0.0;

      if (dist2D(ev.point, enemy) < cfg.min_attack_radius) {
        continue;
      }
      ev.feasible = isPointFeasible(ev.point, costmap, cfg, ev.cost);
      if (!ev.feasible) {
        continue;
      }

      ev.has_los = !cfg.check_los ||
                   hasLineOfSight(ev.point, enemy, costmap, cfg.los_obstacle_cost);
      const double d_robot = dist2D(ev.point, robot);
      const double d_enemy = dist2D(ev.point, enemy);
      ev.score = 0.35 * d_robot + 1.5 * std::abs(d_enemy - cfg.attack_radius) +
                 0.02 * static_cast<double>(ev.cost);

      out_evals.push_back(ev);
      if (ev.has_los && (!found_los || ev.score < best_los.score)) {
        found_los = true;
        best_los = ev;
      }
      if (!found_any || ev.score < best_any.score) {
        found_any = true;
        best_any = ev;
      }
    }
  }

  if (found_los) {
    out_best = best_los;
    return true;
  }
  if (found_any) {
    out_best = best_any;
    return true;
  }

  // Step 2: Ray-fallback along proj -> anchor
  const double step = 0.25;
  for (double r = proj_r; r >= 0.0; r -= step) {
    CandidateEval ev;
    ev.point.x = cfg.anchor_point.x + ux * r;
    ev.point.y = cfg.anchor_point.y + uy * r;
    ev.point.z = 0.0;
    ev.point = cfg.fence.clampInto(ev.point);
    if (dist2D(ev.point, enemy) < cfg.min_attack_radius) {
      continue;
    }
    ev.feasible = isPointFeasible(ev.point, costmap, cfg, ev.cost);
    if (ev.feasible) {
      ev.has_los = !cfg.check_los ||
                   hasLineOfSight(ev.point, enemy, costmap, cfg.los_obstacle_cost);
      ev.score = dist2D(ev.point, robot);
      out_evals.push_back(ev);
      out_best = ev;
      return true;
    }
  }
  return false;
}

PoseStamped CalculateAttackPoseAction::createAttackPose(
  const Point & attack_point, const Point & enemy_position, const std::string & frame_id) const
{
  PoseStamped pose;
  pose.header.frame_id = frame_id;
  pose.header.stamp = node_->now();
  pose.pose.position = attack_point;
  pose.pose.position.z = 0.0;

  const double dx = enemy_position.x - attack_point.x;
  const double dy = enemy_position.y - attack_point.y;
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, std::atan2(dy, dx));
  pose.pose.orientation = tf2::toMsg(q);
  return pose;
}

void CalculateAttackPoseAction::appendFenceMarker(
  const std::string & frame_id, const Config & cfg, visualization_msgs::msg::MarkerArray & msg)
{
  if (!cfg.fence.enabled) {
    return;
  }
  Point center = cfg.use_anchor ? cfg.anchor_point : Point();
  if (!cfg.use_anchor) {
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

void CalculateAttackPoseAction::publishIdleMarkers(
  const std::string & frame_id, const Config & cfg, bool force)
{
  if (!cfg.visualize || !marker_pub_) {
    return;
  }
  const auto now = std::chrono::steady_clock::now();
  const double since_last = std::chrono::duration<double>(now - last_viz_time_).count();
  const double min_idle_period = cfg.anchor_is_self ? 0.15 : 1.0;
  if (!force && !viz_was_active_ && since_last < min_idle_period) {
    return;
  }
  last_viz_time_ = now;
  viz_was_active_ = false;

  visualization_msgs::msg::MarkerArray msg;
  visualization_msgs::msg::Marker clear_all;
  clear_all.action = visualization_msgs::msg::Marker::DELETEALL;
  msg.markers.push_back(clear_all);

  if (cfg.use_anchor) {
    visualization_msgs::msg::Marker anchor;
    anchor.header.frame_id = frame_id;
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
      msg.markers.push_back(makeCircleMarker(
        frame_id, "tether_ring", 0, cfg.anchor_point, cfg.move_radius, 0.04, 0.04,
        0.0f, 0.85f, 0.95f, 0.55f));
    }
    if (cfg.sense_radius > 0.0) {
      msg.markers.push_back(makeCircleMarker(
        frame_id, "sense_ring", 0, cfg.anchor_point, cfg.sense_radius, 0.03, 0.03,
        0.75f, 0.35f, 1.0f, 0.40f));
    }
  }
  appendFenceMarker(frame_id, cfg, msg);
  marker_pub_->publish(msg);
}

void CalculateAttackPoseAction::publishActiveMarkers(
  const std::string & frame_id, const Point & enemy, const CandidateEval & best,
  const std::vector<CandidateEval> & evals, const Config & cfg)
{
  if (!cfg.visualize || !marker_pub_) {
    return;
  }
  const auto now = std::chrono::steady_clock::now();
  const double since_last = std::chrono::duration<double>(now - last_viz_time_).count();
  if (viz_was_active_ && since_last < 0.15) {
    return;
  }
  last_viz_time_ = now;
  viz_was_active_ = true;

  visualization_msgs::msg::MarkerArray msg;
  visualization_msgs::msg::Marker clear_all;
  clear_all.action = visualization_msgs::msg::Marker::DELETEALL;
  msg.markers.push_back(clear_all);

  // Anchor & guard rings
  if (cfg.use_anchor) {
    visualization_msgs::msg::Marker anchor;
    anchor.header.frame_id = frame_id;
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
      msg.markers.push_back(makeCircleMarker(
        frame_id, "tether_ring", 0, cfg.anchor_point, cfg.move_radius, 0.04, 0.05,
        0.0f, 0.9f, 1.0f, 0.75f));
    }
    if (cfg.sense_radius > 0.0) {
      msg.markers.push_back(makeCircleMarker(
        frame_id, "sense_ring", 0, cfg.anchor_point, cfg.sense_radius, 0.03, 0.04,
        0.85f, 0.3f, 1.0f, 0.55f));
    }
  }
  appendFenceMarker(frame_id, cfg, msg);

  // Enemy sphere
  visualization_msgs::msg::Marker enemy_marker;
  enemy_marker.header.frame_id = frame_id;
  enemy_marker.ns = "enemy";
  enemy_marker.id = 0;
  enemy_marker.type = visualization_msgs::msg::Marker::SPHERE;
  enemy_marker.action = visualization_msgs::msg::Marker::ADD;
  enemy_marker.pose.position = enemy;
  enemy_marker.pose.position.z = 0.25;
  enemy_marker.pose.orientation.w = 1.0;
  enemy_marker.scale.x = enemy_marker.scale.y = enemy_marker.scale.z = 0.38;
  enemy_marker.color.r = 1.0f;
  enemy_marker.color.g = 0.2f;
  enemy_marker.color.b = 0.2f;
  enemy_marker.color.a = 1.0f;
  msg.markers.push_back(enemy_marker);

  // Preferred attack radius ring around enemy
  msg.markers.push_back(makeCircleMarker(
    frame_id, "range", 0, enemy, cfg.attack_radius, 0.05, 0.04, 0.25f, 0.55f, 1.0f, 0.65f));

  // Candidate points (capped to avoid RViz bloat)
  const size_t step = std::max<size_t>(1, evals.size() / 96);
  int cand_id = 0;
  for (size_t i = 0; i < evals.size(); i += step) {
    const auto & ev = evals[i];
    visualization_msgs::msg::Marker m;
    m.header.frame_id = frame_id;
    m.ns = "candidates";
    m.id = cand_id++;
    m.type = visualization_msgs::msg::Marker::SPHERE;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.position = ev.point;
    m.pose.position.z = 0.08;
    m.pose.orientation.w = 1.0;
    m.scale.x = m.scale.y = m.scale.z = ev.feasible ? 0.14 : 0.10;
    if (!ev.feasible) {
      m.color.r = 0.5f;
      m.color.g = 0.5f;
      m.color.b = 0.5f;
      m.color.a = 0.25f;
    } else if (ev.has_los) {
      m.color.r = 0.1f;
      m.color.g = 0.9f;
      m.color.b = 0.4f;
      m.color.a = 0.65f;
    } else {
      m.color.r = 1.0f;
      m.color.g = 0.65f;
      m.color.b = 0.0f;
      m.color.a = 0.45f;
    }
    msg.markers.push_back(m);
  }

  // Selected attack pose arrow
  visualization_msgs::msg::Marker best_arrow;
  best_arrow.header.frame_id = frame_id;
  best_arrow.ns = "best";
  best_arrow.id = 0;
  best_arrow.type = visualization_msgs::msg::Marker::ARROW;
  best_arrow.action = visualization_msgs::msg::Marker::ADD;
  const auto attack_pose = createAttackPose(best.point, enemy, frame_id);
  best_arrow.pose = attack_pose.pose;
  best_arrow.pose.position.z = 0.2;
  best_arrow.scale.x = 0.55;
  best_arrow.scale.y = 0.16;
  best_arrow.scale.z = 0.16;
  best_arrow.color.r = 0.0f;
  best_arrow.color.g = 1.0f;
  best_arrow.color.b = 0.2f;
  best_arrow.color.a = 1.0f;
  msg.markers.push_back(best_arrow);

  // LOS line between attack pose and enemy
  visualization_msgs::msg::Marker los_line;
  los_line.header.frame_id = frame_id;
  los_line.ns = "los_ray";
  los_line.id = 0;
  los_line.type = visualization_msgs::msg::Marker::LINE_STRIP;
  los_line.action = visualization_msgs::msg::Marker::ADD;
  los_line.pose.orientation.w = 1.0;
  los_line.scale.x = 0.05;
  if (best.has_los) {
    los_line.color.r = 0.2f;
    los_line.color.g = 1.0f;
    los_line.color.b = 0.3f;
    los_line.color.a = 0.9f;
  } else {
    los_line.color.r = 1.0f;
    los_line.color.g = 0.55f;
    los_line.color.b = 0.0f;
    los_line.color.a = 0.85f;
  }
  Point p_start = best.point;
  p_start.z = 0.2;
  Point p_end = enemy;
  p_end.z = 0.2;
  los_line.points.push_back(p_start);
  los_line.points.push_back(p_end);
  msg.markers.push_back(los_line);

  marker_pub_->publish(msg);
}

BT::NodeStatus CalculateAttackPoseAction::tick()
{
  const auto now = std::chrono::steady_clock::now();
  if (has_ticked_once_) {
    const double tick_gap = std::chrono::duration<double>(now - last_tick_time_).count();
    if (tick_gap > 0.45) {
      // Subtree was suspended externally (e.g. Low-HP/Bullet retreat, Death, MatchStageGate):
      // discard stale pursuit/origin state so no old ghost target is chased on resume.
      pursuit_active_ = false;
      has_last_enemy_ = false;
      has_last_attack_ = false;
      has_last_lock_robot_pose_ = false;
      shared_state_->resetAll();
    }
  }
  has_ticked_once_ = true;
  last_tick_time_ = now;
  setOutput("pursuit_state", shared_state_);

  Config cfg = readConfig();

  auto global_costmap = getInput<nav_msgs::msg::OccupancyGrid>("message");
  if (!global_costmap || global_costmap->data.empty()) {
    shared_state_->pursuit_active = false;
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 3000,
      "CalculateAttackPose: waiting for global_costmap...");
    return BT::NodeStatus::FAILURE;
  }

  const std::string global_frame =
    global_costmap->header.frame_id.empty() ? "map" : global_costmap->header.frame_id;

  PoseStamped robot_pose;
  const bool has_robot_pose = lookupRobotPose(global_frame, cfg.robot_base_frame, robot_pose);
  if (cfg.anchor_is_self) {
    if (!has_robot_pose) {
      shared_state_->pursuit_active = false;
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 2000,
        "CalculateAttackPose(self-anchor): waiting for robot TF (%s -> %s)",
        global_frame.c_str(), cfg.robot_base_frame.c_str());
      return BT::NodeStatus::FAILURE;
    }
    cfg.anchor_point = robot_pose.pose.position;
    cfg.anchor_point.z = 0.0;
  }

  auto publish_idle_if_not_searching = [&]() {
    if (!shared_state_->pending_search && !shared_state_->search_active) {
      publishIdleMarkers(global_frame, cfg, viz_was_active_);
    } else {
      viz_was_active_ = false;
    }
  };

  auto trigger_disengage_search = [&]() {
    if (pursuit_active_ && has_last_enemy_) {
      shared_state_->pursuit_active = false;
      shared_state_->pending_search = true;
      shared_state_->loss_seq++;
      shared_state_->loss_trigger_time = now;
      shared_state_->last_enemy_point = last_valid_enemy_.point;
      shared_state_->last_enemy_frame = global_frame;
      if (has_robot_pose) {
        shared_state_->disengage_robot_pose = robot_pose;
        shared_state_->disengage_robot_pose.pose.position.z = 0.0;
        shared_state_->has_disengage_robot_pose = true;
      } else {
        shared_state_->has_disengage_robot_pose = false;
      }
      if (has_last_lock_robot_pose_) {
        shared_state_->loss_robot_pose = last_lock_robot_pose_;
        shared_state_->has_loss_robot_pose = true;
      } else if (has_robot_pose) {
        shared_state_->loss_robot_pose = robot_pose;
        shared_state_->loss_robot_pose.pose.position.z = 0.0;
        shared_state_->has_loss_robot_pose = true;
      } else {
        shared_state_->has_loss_robot_pose = false;
      }
    } else {
      shared_state_->pursuit_active = false;
    }
    pursuit_active_ = false;
    has_last_attack_ = false;
    has_last_enemy_ = false;
    has_last_lock_robot_pose_ = false;
  };

  auto tracker_target = getInput<rm_interfaces::msg::Target>("tracker_port");
  if (!tracker_target) {
    pursuit_active_ = false;
    has_last_attack_ = false;
    shared_state_->pursuit_active = false;
    publish_idle_if_not_searching();
    return BT::NodeStatus::FAILURE;
  }

  PointStamped active_enemy;
  bool enemy_valid = false;

  const bool id_ignored =
    !tracker_target->id.empty() && cfg.ignore_ids.count(tracker_target->id) > 0;

  if (tracker_target->tracking && id_ignored) {
    // Explicitly exempted target ID (e.g. engineer/outpost/base): disengage without lost-target search
    pursuit_active_ = false;
    has_last_attack_ = false;
    has_last_enemy_ = false;
    has_last_lock_robot_pose_ = false;
    shared_state_->pursuit_active = false;
    if (!shared_state_->search_active) {
      shared_state_->pending_search = false;
      shared_state_->has_origin_pose = false;
      shared_state_->has_loss_robot_pose = false;
    }
    publish_idle_if_not_searching();
    return BT::NodeStatus::FAILURE;
  }

  if (tracker_target->tracking && !id_ignored) {
    PointStamped raw_enemy;
    raw_enemy.header = tracker_target->header;
    raw_enemy.point = tracker_target->position;
    if (transformEnemyPoint(raw_enemy, global_frame, cfg.transform_tolerance, active_enemy)) {
      enemy_valid = true;
    }
  } else if (has_last_enemy_ && pursuit_active_ && cfg.lost_timeout_sec > 0.0) {
    // Visual dropout tolerance: briefly hold last valid enemy pose
    const double lost_sec = std::chrono::duration<double>(now - last_valid_enemy_time_).count();
    if (lost_sec <= cfg.lost_timeout_sec) {
      active_enemy = last_valid_enemy_;
      enemy_valid = true;
    }
  }

  if (!enemy_valid) {
    trigger_disengage_search();
    publish_idle_if_not_searching();
    return BT::NodeStatus::FAILURE;
  }

  // Guard alert radius check (with exit hysteresis to prevent oscillation on boundary)
  if (cfg.use_anchor && cfg.sense_radius > 0.0) {
    const double dist_to_anchor = dist2D(active_enemy.point, cfg.anchor_point);
    const double limit =
      pursuit_active_ ? (cfg.sense_radius + cfg.sense_exit_hysteresis) : cfg.sense_radius;
    if (dist_to_anchor > limit) {
      trigger_disengage_search();
      publish_idle_if_not_searching();
      return BT::NodeStatus::FAILURE;
    }
  }

  // Record latest valid in-range enemy pose and robot pose at last locked frame
  if (tracker_target->tracking && !id_ignored) {
    last_valid_enemy_ = active_enemy;
    last_valid_enemy_time_ = now;
    has_last_enemy_ = true;
    if (has_robot_pose) {
      last_lock_robot_pose_ = robot_pose;
      last_lock_robot_pose_.pose.position.z = 0.0;
      has_last_lock_robot_pose_ = true;
    }
  }

  // Ensure robot pose in global_frame is available
  if (!has_robot_pose) {
    shared_state_->pursuit_active = false;
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 2000,
      "CalculateAttackPose: failed to lookup robot TF (%s -> %s)",
      global_frame.c_str(), cfg.robot_base_frame.c_str());
    return BT::NodeStatus::FAILURE;
  }

  // Multi-ring search around enemy, with tether projection + ray-fallback
  std::vector<CandidateEval> evals;
  CandidateEval best;
  bool found = searchMultiRingAroundEnemy(
    active_enemy.point, robot_pose.pose.position, *global_costmap, cfg, evals, best);
  if (!found) {
    found = searchTetherFallback(
      active_enemy.point, robot_pose.pose.position, *global_costmap, cfg, evals, best);
  }

  if (!found) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 2000,
      "CalculateAttackPose: no feasible attack point found for enemy (%.2f, %.2f)",
      active_enemy.point.x, active_enemy.point.y);
    trigger_disengage_search();
    publish_idle_if_not_searching();
    return BT::NodeStatus::FAILURE;
  }

  // Output deadband: keep previous attack pose if shift is small and previous pose remains valid
  if (has_last_attack_ && cfg.update_deadband > 0.0) {
    int8_t prev_cost = -1;
    const bool prev_feasible = isPointFeasible(last_attack_point_, *global_costmap, cfg, prev_cost);
    const bool prev_los =
      !cfg.check_los ||
      hasLineOfSight(last_attack_point_, active_enemy.point, *global_costmap, cfg.los_obstacle_cost);
    const bool los_ok = !best.has_los || prev_los;
    if (
      prev_feasible && los_ok &&
      dist2D(best.point, last_attack_point_) < cfg.update_deadband)
    {
      best.point = last_attack_point_;
      best.cost = prev_cost;
      best.has_los = prev_los;
    }
  }

  // Latch pre-pursuit robot pose at the start of an engagement (preserved across mid-search re-locks)
  if (!shared_state_->has_origin_pose) {
    shared_state_->origin_pose = robot_pose;
    shared_state_->origin_pose.pose.position.z = 0.0;
    shared_state_->has_origin_pose = true;
  }
  shared_state_->pursuit_active = true;
  shared_state_->pending_search = false;
  shared_state_->last_enemy_point = active_enemy.point;
  shared_state_->last_enemy_frame = global_frame;

  pursuit_active_ = true;
  has_last_attack_ = true;
  last_attack_point_ = best.point;
  last_attack_has_los_ = best.has_los;

  const auto attack_pose = createAttackPose(best.point, active_enemy.point, global_frame);
  setOutput("goal", attack_pose);

  publishActiveMarkers(global_frame, active_enemy.point, best, evals, cfg);
  return BT::NodeStatus::SUCCESS;
}

}  // namespace rm_behavior_tree

#include "behaviortree_ros2/plugins.hpp"
CreateRosNodePlugin(rm_behavior_tree::CalculateAttackPoseAction, "CalculateAttackPose");
