#ifndef RM_BEHAVIOR_TREE__PLUGINS__ACTION__SEARCH_LAST_TARGET_HPP_
#define RM_BEHAVIOR_TREE__PLUGINS__ACTION__SEARCH_LAST_TARGET_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "behaviortree_ros2/ros_node_params.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rm_behavior_tree/half_plane_fence.hpp"
#include "rm_behavior_tree/pursuit_shared_state.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace rm_behavior_tree
{

class SearchLastTarget : public BT::StatefulActionNode
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using ActionClient = rclcpp_action::Client<NavigateToPose>;
  using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;
  using Point = geometry_msgs::msg::Point;
  using PoseStamped = geometry_msgs::msg::PoseStamped;

  SearchLastTarget(
    const std::string & name, const BT::NodeConfig & conf, const BT::RosNodeParams & params);

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<PursuitSharedStatePtr>(
        "pursuit_state", "{pursuit_state}",
        "Shared pursuit state written by CalculateAttackPose"),
      BT::InputPort<nav_msgs::msg::OccupancyGrid>(
        "global_costmap", "{global_costmap}",
        "Global costmap used to snap target off obstacle/inflation cells"),
      BT::InputPort<std::string>(
        "anchor_pose", "",
        "Optional fixed guard anchor (`x;y` or `x;y;z;qx;qy;qz;qw`). Leave empty/`self`/`none` "
        "when unconstrained by a fixed map tether"),
      BT::InputPort<double>(
        "move_radius", 3.5,
        "Max tether radius around fixed anchor (m). <=0 disables tether clamping"),
      BT::InputPort<double>(
        "sense_radius", 6.0, "Guard alert radius around fixed anchor for RViz visualization (m)"),
      BT::InputPort<int>(
        "cost_threshold", 50, "Max OccupancyGrid cost [0..100] considered navigable"),
      BT::InputPort<int>(
        "los_obstacle_cost", 100, "OccupancyGrid cost treated as LOS-blocking wall"),
      BT::InputPort<double>(
        "dwell_sec", 1.5,
        "Seconds to dwell at enemy's last coordinate for 360-deg gimbal scan confirmation"),
      BT::InputPort<double>(
        "nav_timeout_sec", 15.0, "Max seconds allowed per navigation leg before fallback"),
      BT::InputPort<bool>(
        "return_to_origin", false,
        "Navigate back to a recorded self pose after scan dwell completes"),
      BT::InputPort<std::string>(
        "return_mode", "loss_pose",
        "Return pose when return_to_origin=true: `loss_pose` (robot pose at target loss) or "
        "`origin` (pre-pursuit standby pose)"),
      BT::InputPort<std::string>(
        "action_name", "navigate_to_pose", "Nav2 NavigateToPose action server name"),
      BT::InputPort<std::string>(
        "topic_name", "calculate_attack_pose", "RViz MarkerArray visualization topic"),
      BT::InputPort<bool>("visualize", true, "Publish RViz visualization markers"),
      BT::InputPort<std::string>(
        "fence_half_plane", "",
        "Optional half-plane fence `x0;y0;nx;ny[;margin]` (normal points to allowed side). "
        "Search goal is clamped inside it. Empty/`none` disables"),
    };
  }

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  enum class Phase
  {
    IDLE,
    NAV_TO_LAST_ENEMY,
    DWELL_SCAN,
    NAV_RETURN_ORIGIN,
  };

  enum class ReturnMode
  {
    LOSS_POSE,
    ORIGIN,
  };

  struct Config
  {
    bool use_fixed_anchor = false;
    Point anchor_point{};
    double move_radius = 3.5;
    double sense_radius = 6.0;
    int cost_threshold = 50;
    int los_obstacle_cost = 100;
    double dwell_sec = 1.5;
    double nav_timeout_sec = 15.0;
    bool return_to_origin = false;
    ReturnMode return_mode = ReturnMode::LOSS_POSE;
    std::string action_name = "navigate_to_pose";
    std::string topic_name = "calculate_attack_pose";
    bool visualize = true;
    HalfPlaneFence fence;
  };

  Config readConfig() const;
  static bool parseFixedAnchor(const std::string & str, Point & out_point);
  static ReturnMode parseReturnMode(const std::string & str);
  bool selectReturnPose(const Config & cfg, PoseStamped & out_pose) const;

  bool ensureRosInterfaces(const Config & cfg);
  bool dispatchGoal(const PoseStamped & goal_pose, const char * tag);
  void cancelCurrentGoal();

  static bool worldToGrid(
    const Point & p, const nav_msgs::msg::OccupancyGrid & costmap, int & cx, int & cy);
  static int8_t queryCost(const Point & p, const nav_msgs::msg::OccupancyGrid & costmap);
  static bool hasLineOfSight(
    const Point & from, const Point & to, const nav_msgs::msg::OccupancyGrid & costmap,
    int los_obstacle_cost);

  PoseStamped computeSearchGoal(
    const Point & last_enemy, const std::string & frame_id, bool has_robot_pose,
    const PoseStamped & robot_pose, const nav_msgs::msg::OccupancyGrid * costmap,
    const Config & cfg) const;

  PoseStamped computeReturnGoal(
    const PoseStamped & origin_pose, const nav_msgs::msg::OccupancyGrid * costmap,
    const Config & cfg) const;

  BT::NodeStatus transitionAfterDwell(
    const nav_msgs::msg::OccupancyGrid * costmap, const Config & cfg);

  void finishAndCleanup(bool clear_origin, const Config & cfg);
  void publishMarkers(const Config & cfg, bool force);
  void clearMarkers(const Config & cfg);
  static void appendFenceMarker(
    const std::string & frame_id, const Config & cfg, visualization_msgs::msg::MarkerArray & msg);

  std::weak_ptr<rclcpp::Node> node_;
  std::string default_action_name_;
  std::string current_action_name_;
  std::string current_topic_name_;

  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor callback_executor_;
  ActionClient::SharedPtr action_client_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;

  Phase phase_ = Phase::IDLE;
  PursuitSharedStatePtr active_state_;
  uint64_t active_loss_seq_ = 0;

  std::string active_frame_ = "map";
  Point last_enemy_point_{};
  PoseStamped search_goal_pose_{};
  PoseStamped return_goal_pose_{};

  uint64_t goal_seq_ = 0;
  GoalHandle::SharedPtr active_goal_handle_;
  bool pending_result_ = false;
  rclcpp_action::ResultCode last_result_code_ = rclcpp_action::ResultCode::UNKNOWN;
  bool goal_rejected_ = false;

  std::chrono::steady_clock::time_point phase_start_time_{};
  std::chrono::steady_clock::time_point last_viz_time_{};
};

}  // namespace rm_behavior_tree

#endif  // RM_BEHAVIOR_TREE__PLUGINS__ACTION__SEARCH_LAST_TARGET_HPP_
