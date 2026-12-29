#ifndef RM_BEHAVIOR_TREE__PURSUIT_SHARED_STATE_HPP_
#define RM_BEHAVIOR_TREE__PURSUIT_SHARED_STATE_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

namespace rm_behavior_tree
{

struct PursuitSharedState
{
  bool pursuit_active = false;
  bool search_active = false;
  bool pending_search = false;

  uint64_t loss_seq = 0;
  uint64_t consumed_loss_seq = 0;
  std::chrono::steady_clock::time_point loss_trigger_time{};

  geometry_msgs::msg::Point last_enemy_point{};
  std::string last_enemy_frame = "map";

  bool has_disengage_robot_pose = false;
  geometry_msgs::msg::PoseStamped disengage_robot_pose{};

  bool has_loss_robot_pose = false;
  geometry_msgs::msg::PoseStamped loss_robot_pose{};

  bool has_origin_pose = false;
  geometry_msgs::msg::PoseStamped origin_pose{};

  void resetAll()
  {
    pursuit_active = false;
    search_active = false;
    pending_search = false;
    consumed_loss_seq = loss_seq;
    has_disengage_robot_pose = false;
    has_loss_robot_pose = false;
    has_origin_pose = false;
  }
};

using PursuitSharedStatePtr = std::shared_ptr<PursuitSharedState>;

}  // namespace rm_behavior_tree

#endif  // RM_BEHAVIOR_TREE__PURSUIT_SHARED_STATE_HPP_
