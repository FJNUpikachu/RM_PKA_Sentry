#ifndef RM_BEHAVIOR_TREE__PLUGINS__ACTION__PATROL_WAYPOINTS_HPP_
#define RM_BEHAVIOR_TREE__PLUGINS__ACTION__PATROL_WAYPOINTS_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "behaviortree_cpp/action_node.h"
#include "behaviortree_ros2/ros_node_params.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace rm_behavior_tree
{

/**
 * @brief 先到达入口点（如中心控制区）再沿闭合/开环航点列表持续巡逻的 StatefulActionNode。
 *
 * - 支持任意可抢占打断（追击/低血回补/死亡/赛前门控触发 onHalted() 时仅取消自身 Nav2 目标句柄）；
 * - 内置 Nav2 RateController 过早 SUCCEEDED 防护（若到位时仍距新目标较远且耗时极短则自动重发）；
 * - 独立在 topic_name（默认 patrol_route）发布绿色巡逻框、航点与当前巡逻目标箭头的 RViz MarkerArray。
 */
class PatrolWaypoints : public BT::StatefulActionNode
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using ActionClient = rclcpp_action::Client<NavigateToPose>;
  using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;
  using PoseStamped = geometry_msgs::msg::PoseStamped;
  using Point = geometry_msgs::msg::Point;

  PatrolWaypoints(
    const std::string & name, const BT::NodeConfig & conf, const BT::RosNodeParams & params);

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>(
        "entry_pose", "",
        "Optional entry pose reached before patrolling (`x;y`, `x;y;yaw`, or `x;y;z;qx;qy;qz;qw`)"),
      BT::InputPort<double>(
        "entry_tolerance", 0.35,
        "If robot is already within this distance (m) of entry_pose on start, enter patrol directly"),
      BT::InputPort<std::string>(
        "waypoints", "",
        "Pipe-separated patrol waypoints (`x1;y1 | x2;y2 | x3;y3 | x4;y4`, or 3/7-field poses)"),
      BT::InputPort<bool>("loop", true, "Loop continuously through waypoints"),
      BT::InputPort<double>("dwell_sec", 0.0, "Optional dwell time (s) at each waypoint"),
      BT::InputPort<double>(
        "switch_dist", 0.0,
        "Optional early-advance distance (m) before corner; <=0 waits for Nav2 SUCCEEDED"),
      BT::InputPort<double>("nav_timeout_sec", 25.0, "Max seconds per navigation leg before retry/skip"),
      BT::InputPort<std::string>(
        "robot_base_frame", "base_footprint",
        "Robot TF frame (auto-falls back to chassis/base_link)"),
      BT::InputPort<std::string>(
        "action_name", "navigate_to_pose", "Nav2 NavigateToPose action server name"),
      BT::InputPort<std::string>(
        "topic_name", "patrol_route", "RViz MarkerArray topic for green patrol loop visualization"),
      BT::InputPort<bool>("visualize", true, "Publish RViz MarkerArray visualization"),
    };
  }

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  enum class Phase
  {
    IDLE,
    NAV_ENTRY,
    NAV_PATROL,
    DWELL,
    RETRY_WAIT,
  };

  struct Config
  {
    bool has_entry = false;
    PoseStamped entry_pose;
    double entry_tolerance = 0.35;
    std::vector<PoseStamped> waypoints;
    bool loop = true;
    double dwell_sec = 0.0;
    double switch_dist = 0.0;
    double nav_timeout_sec = 25.0;
    std::string robot_base_frame = "base_footprint";
    std::string action_name = "navigate_to_pose";
    std::string topic_name = "patrol_route";
    bool visualize = true;
  };

  struct SharedTf
  {
    std::shared_ptr<tf2_ros::Buffer> buffer;
    std::shared_ptr<tf2_ros::TransformListener> listener;
  };

  static std::shared_ptr<SharedTf> getSharedTf(const std::shared_ptr<rclcpp::Node> & node);
  static bool parsePoseToken(const std::string & str, PoseStamped & out_pose, bool & explicit_yaw);
  static std::vector<PoseStamped> parseWaypoints(const std::string & str, bool loop);

  Config readConfig() const;
  bool ensureRosInterfaces(const Config & cfg);
  bool lookupRobotPose(const std::string & preferred_base_frame, Point & out_pos) const;
  size_t chooseNearestWaypoint(const std::vector<PoseStamped> & wps, const Point & pos) const;

  bool dispatchGoal(const PoseStamped & goal_pose, const char * tag);
  void cancelCurrentGoal();
  void publishMarkers(const Config & cfg, bool active, bool force);

  std::weak_ptr<rclcpp::Node> node_;
  std::string default_action_name_;
  std::string current_action_name_;
  std::string current_topic_name_;

  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor callback_executor_;
  ActionClient::SharedPtr action_client_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  std::shared_ptr<SharedTf> shared_tf_;

  Phase phase_ = Phase::IDLE;
  Phase retry_target_phase_ = Phase::NAV_ENTRY;
  Config active_cfg_;
  size_t wp_idx_ = 0;

  uint64_t goal_seq_ = 0;
  GoalHandle::SharedPtr active_goal_handle_;
  bool goal_dispatched_ = false;
  bool pending_result_ = false;
  bool goal_rejected_ = false;
  rclcpp_action::ResultCode last_result_code_ = rclcpp_action::ResultCode::UNKNOWN;
  int premature_retry_count_ = 0;

  PoseStamped current_goal_pose_;
  std::chrono::steady_clock::time_point phase_start_time_{};
  std::chrono::steady_clock::time_point last_dispatch_attempt_{};
  std::chrono::steady_clock::time_point last_viz_time_{};
};

}  // namespace rm_behavior_tree

#endif  // RM_BEHAVIOR_TREE__PLUGINS__ACTION__PATROL_WAYPOINTS_HPP_
