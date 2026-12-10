#ifndef GAZEBO_ROS_VELODYNE_LASER_H_
#define GAZEBO_ROS_VELODYNE_LASER_H_

#include <gazebo_ros/node.hpp>
#include <gazebo/plugins/RayPlugin.hh>
#include <gazebo/sensors/RaySensor.hh>
#include <gazebo/sensors/SensorTypes.hh>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <string>

namespace gazebo
{
class GazeboRosVelodyneLaser : public RayPlugin
{
public:
  GazeboRosVelodyneLaser();
  ~GazeboRosVelodyneLaser() override = default;

  void Load(sensors::SensorPtr parent, sdf::ElementPtr sdf) override;
  void OnNewLaserScans() override;

private:
  void OnNewRollingLaserScans();

  sensors::RaySensorPtr parent_ray_sensor_;
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  std::string topic_name_;
  std::string frame_name_;
  bool organize_cloud_{false};
  bool rolling_scan_{true};
  double min_intensity_;
  double min_range_{0.0};
  double max_range_{0.0};
  double gaussian_noise_{0.0};

  physics::WorldPtr world_;
  physics::LinkPtr parent_link_;
  ignition::math::Pose3d sensor_pose_in_parent_;
};
}  // namespace gazebo

#endif
