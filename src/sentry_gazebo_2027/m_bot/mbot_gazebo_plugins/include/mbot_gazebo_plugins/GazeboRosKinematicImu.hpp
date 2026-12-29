#ifndef MBOT_GAZEBO_PLUGINS__GAZEBO_ROS_KINEMATIC_IMU_HPP_
#define MBOT_GAZEBO_PLUGINS__GAZEBO_ROS_KINEMATIC_IMU_HPP_

#include <random>
#include <string>

#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <ignition/math/Pose3.hh>
#include <ignition/math/Vector3.hh>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

namespace gazebo
{

class GazeboRosKinematicImu : public ModelPlugin
{
public:
  GazeboRosKinematicImu() = default;
  ~GazeboRosKinematicImu() override = default;

  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override;

private:
  void OnUpdate();

  physics::ModelPtr model_;
  physics::LinkPtr link_;
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  event::ConnectionPtr update_connection_;

  ignition::math::Pose3d offset_{ignition::math::Pose3d::Zero};
  std::string frame_id_{"livox_frame"};
  double period_{0.005};
  double gravity_{9.81};
  double accel_noise_{0.0};
  double gyro_noise_{0.0};

  bool started_{false};
  double t0_{0.0};
  ignition::math::Vector3d v0_{ignition::math::Vector3d::Zero};
  ignition::math::Vector3d w_sum_{ignition::math::Vector3d::Zero};
  int w_count_{0};

  std::mt19937 rng_{42};
  std::normal_distribution<double> normal_dist_{0.0, 1.0};
};

}  // namespace gazebo

#endif  // MBOT_GAZEBO_PLUGINS__GAZEBO_ROS_KINEMATIC_IMU_HPP_
