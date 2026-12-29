// Copyright 2025 Lihan Chen
// Enhanced for RM 2027 Sentry tethered multi-ring LOS pursuit.

#ifndef RM_BEHAVIOR_TREE__PLUGINS__ACTION__CALCULATE_ATTACK_POSE_HPP_
#define RM_BEHAVIOR_TREE__PLUGINS__ACTION__CALCULATE_ATTACK_POSE_HPP_

#include <chrono>
#include <memory>
#include <string>
#include <unordered_set>
#include <vector>

#include "behaviortree_cpp/condition_node.h"
#include "behaviortree_ros2/ros_node_params.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rm_behavior_tree/half_plane_fence.hpp"
#include "rm_behavior_tree/pursuit_shared_state.hpp"
#include "rm_interfaces/msg/target.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace rm_behavior_tree
{

using PointStamped = geometry_msgs::msg::PointStamped;
using Point = geometry_msgs::msg::Point;
using PoseStamped = geometry_msgs::msg::PoseStamped;

class CalculateAttackPoseAction : public BT::ConditionNode
{
public:
  CalculateAttackPoseAction(
    const std::string & instance_name, const BT::NodeConfig & conf,
    const BT::RosNodeParams & params);

  BT::NodeStatus tick() override;

  static BT::PortsList providedPorts();

private:
  struct Config
  {
    bool use_anchor = false;
    bool anchor_is_self = false;
    Point anchor_point;
    double sense_radius = 6.0;
    double sense_exit_hysteresis = 0.5;
    double move_radius = 3.5;
    double attack_radius = 2.0;
    double min_attack_radius = 1.2;
    double max_attack_radius = 4.0;
    double radius_step = 0.4;
    int num_sectors = 36;
    int cost_threshold = 50;
    bool check_los = true;
    int los_obstacle_cost = 100;
    double lost_timeout_sec = 1.0;
    double update_deadband = 0.3;
    std::string robot_base_frame = "base_footprint";
    double transform_tolerance = 0.5;
    bool visualize = true;
    std::unordered_set<std::string> ignore_ids;
    HalfPlaneFence fence;  // 半平面电子围栏（如 RMUL 中线，禁止攻击站位越界）
  };

  struct CandidateEval
  {
    Point point;
    int8_t cost = -1;
    bool feasible = false;
    bool has_los = false;
    double score = 1e9;
  };

  struct SharedTf
  {
    std::shared_ptr<tf2_ros::Buffer> buffer;
    std::shared_ptr<tf2_ros::TransformListener> listener;
  };

  static std::shared_ptr<SharedTf> getSharedTf(const std::shared_ptr<rclcpp::Node> & node);

  Config readConfig() const;
  static bool isSelfAnchorKeyword(const std::string & str);
  static bool isNoneAnchorKeyword(const std::string & str);
  static bool parseAnchorString(const std::string & str, Point & out_point);
  static std::unordered_set<std::string> parseIgnoreIds(const std::string & str);

  bool lookupRobotPose(
    const std::string & global_frame, const std::string & preferred_base_frame,
    PoseStamped & robot_pose) const;

  bool transformEnemyPoint(
    const PointStamped & input_point, const std::string & target_frame,
    double transform_timeout, PointStamped & transformed_point) const;

  static bool worldToGrid(
    const Point & p, const nav_msgs::msg::OccupancyGrid & costmap, int & cx, int & cy);

  static int8_t queryCost(const Point & p, const nav_msgs::msg::OccupancyGrid & costmap);

  static bool isPointFeasible(
    const Point & p, const nav_msgs::msg::OccupancyGrid & costmap, const Config & cfg,
    int8_t & out_cost);

  static bool hasLineOfSight(
    const Point & from, const Point & to, const nav_msgs::msg::OccupancyGrid & costmap,
    int los_obstacle_cost);

  std::vector<double> buildSearchRadii(const Config & cfg) const;

  bool searchMultiRingAroundEnemy(
    const Point & enemy, const Point & robot, const nav_msgs::msg::OccupancyGrid & costmap,
    const Config & cfg, std::vector<CandidateEval> & out_evals, CandidateEval & out_best) const;

  bool searchTetherFallback(
    const Point & enemy, const Point & robot, const nav_msgs::msg::OccupancyGrid & costmap,
    const Config & cfg, std::vector<CandidateEval> & out_evals, CandidateEval & out_best) const;

  PoseStamped createAttackPose(
    const Point & attack_point, const Point & enemy_position, const std::string & frame_id) const;

  void publishActiveMarkers(
    const std::string & frame_id, const Point & enemy, const CandidateEval & best,
    const std::vector<CandidateEval> & evals, const Config & cfg);

  void publishIdleMarkers(const std::string & frame_id, const Config & cfg, bool force);
  static void appendFenceMarker(
    const std::string & frame_id, const Config & cfg, visualization_msgs::msg::MarkerArray & msg);

  std::shared_ptr<rclcpp::Node> node_;
  std::shared_ptr<SharedTf> shared_tf_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;

  bool pursuit_active_ = false;
  bool has_last_enemy_ = false;
  PointStamped last_valid_enemy_;
  std::chrono::steady_clock::time_point last_valid_enemy_time_;

  bool has_last_lock_robot_pose_ = false;
  PoseStamped last_lock_robot_pose_;

  bool has_last_attack_ = false;
  Point last_attack_point_;
  bool last_attack_has_los_ = false;

  std::chrono::steady_clock::time_point last_viz_time_{};
  bool viz_was_active_ = false;

  bool has_ticked_once_ = false;
  std::chrono::steady_clock::time_point last_tick_time_{};
  PursuitSharedStatePtr shared_state_;
};

}  // namespace rm_behavior_tree

#endif  // RM_BEHAVIOR_TREE__PLUGINS__ACTION__CALCULATE_ATTACK_POSE_HPP_
