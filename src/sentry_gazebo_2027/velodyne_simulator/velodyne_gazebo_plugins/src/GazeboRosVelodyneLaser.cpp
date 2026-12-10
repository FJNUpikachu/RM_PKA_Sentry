#include <velodyne_gazebo_plugins/GazeboRosVelodyneLaser.h>

#include <gazebo/common/Time.hh>
#include <gazebo/physics/Link.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/sensors/RaySensor.hh>
#include <gazebo/util/system.hh>
#include <sensor_msgs/msg/point_field.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace gazebo
{
GZ_REGISTER_SENSOR_PLUGIN(GazeboRosVelodyneLaser)

GazeboRosVelodyneLaser::GazeboRosVelodyneLaser()
: min_intensity_(std::numeric_limits<double>::lowest())
{
}

void GazeboRosVelodyneLaser::Load(sensors::SensorPtr parent, sdf::ElementPtr sdf)
{
  RayPlugin::Load(parent, sdf);
  parent_ray_sensor_ = std::dynamic_pointer_cast<sensors::RaySensor>(parent);
  if (!parent_ray_sensor_) {
    gzerr << "GazeboRosVelodyneLaser requires a ray sensor\n";
    return;
  }

  node_ = gazebo_ros::Node::Get(sdf);
  if (!node_) {
    gzerr << "Unable to create the ROS 2 node for GazeboRosVelodyneLaser\n";
    return;
  }

  topic_name_ = sdf->HasElement("topic_name") ?
    sdf->Get<std::string>("topic_name") :
    (sdf->HasElement("topicName") ? sdf->Get<std::string>("topicName") : "velodyne_points");
  frame_name_ = sdf->HasElement("frame_name") ?
    sdf->Get<std::string>("frame_name") :
    (sdf->HasElement("frameName") ? sdf->Get<std::string>("frameName") : "velodyne");
  organize_cloud_ = sdf->HasElement("organize_cloud") && sdf->Get<bool>("organize_cloud");
  rolling_scan_ = !sdf->HasElement("rolling_scan") || sdf->Get<bool>("rolling_scan");
  min_range_ = sdf->HasElement("min_range") ? sdf->Get<double>("min_range") : 0.0;
  max_range_ = sdf->HasElement("max_range") ? sdf->Get<double>("max_range") :
    std::numeric_limits<double>::infinity();
  min_intensity_ = sdf->HasElement("min_intensity") ?
    sdf->Get<double>("min_intensity") : std::numeric_limits<double>::lowest();
  gaussian_noise_ = sdf->HasElement("gaussian_noise") ? sdf->Get<double>("gaussian_noise") :
    (sdf->HasElement("gaussianNoise") ? sdf->Get<double>("gaussianNoise") : 0.0);

  if (rolling_scan_) {
    world_ = physics::get_world(parent_ray_sensor_->WorldName());
    if (world_) {
      auto parent_entity = world_->EntityByName(parent_ray_sensor_->ParentName());
      parent_link_ = boost::dynamic_pointer_cast<physics::Link>(parent_entity);
      if (parent_link_) {
        sensor_pose_in_parent_ = parent_ray_sensor_->Pose();
      }
    }

    if (!parent_link_) {
      rolling_scan_ = false;
      RCLCPP_WARN(
        node_->get_logger(),
        "Rolling Velodyne scan unavailable for sensor parent '%s'; using RaySensor snapshot",
        parent_ray_sensor_->ParentName().c_str());
    }
  }

  publisher_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
    topic_name_, node_->get_qos().get_publisher_qos(topic_name_, rclcpp::SensorDataQoS()));
  parent_ray_sensor_->SetActive(true);
  RCLCPP_INFO(node_->get_logger(), "ROS 2 Velodyne plugin ready: %s (%d x %d rays)",
    topic_name_.c_str(), parent_ray_sensor_->RangeCount(), parent_ray_sensor_->VerticalRangeCount());
}

void GazeboRosVelodyneLaser::OnNewLaserScans()
{
  if (!publisher_ || !parent_ray_sensor_) {
    return;
  }

  if (rolling_scan_) {
    OnNewRollingLaserScans();
    return;
  }

  const int horizontal_count = parent_ray_sensor_->RangeCount();
  const int vertical_count = parent_ray_sensor_->VerticalRangeCount();
  if (horizontal_count <= 0 || vertical_count <= 0) {
    return;
  }

  const double min_angle = parent_ray_sensor_->AngleMin().Radian();
  const double max_angle = parent_ray_sensor_->AngleMax().Radian();
  const double vertical_min_angle = parent_ray_sensor_->VerticalAngleMin().Radian();
  const double vertical_max_angle = parent_ray_sensor_->VerticalAngleMax().Radian();
  const double horizontal_step = horizontal_count > 1 ?
    (max_angle - min_angle) / static_cast<double>(horizontal_count - 1) : 0.0;
  const double vertical_step = vertical_count > 1 ?
    (vertical_max_angle - vertical_min_angle) / static_cast<double>(vertical_count - 1) : 0.0;

  // Point-LIO's simulation configuration uses timestamp_unit = 2, so the
  // PointCloud2 `time` field must be expressed in microseconds.  The sensor
  // runs at 10 Hz in the mbot model, therefore one scan takes 0.1 s.
  const double update_rate = parent_ray_sensor_->UpdateRate();
  const double scan_period = update_rate > 0.0 ? 1.0 / update_rate : 0.1;
  const double sample_time_scale = scan_period * 1.0e6 /
                                   static_cast<double>(horizontal_count);

  constexpr uint32_t point_step = 22;
  sensor_msgs::msg::PointCloud2 message;
  message.header.frame_id = frame_name_;
  const common::Time stamp = parent_ray_sensor_->LastMeasurementTime();
  message.header.stamp.sec = static_cast<int32_t>(stamp.sec);
  message.header.stamp.nanosec = stamp.nsec;
  message.fields.resize(6);
  const char * names[] = {"x", "y", "z", "intensity", "ring", "time"};
  const uint32_t offsets[] = {0, 4, 8, 12, 16, 18};
  const uint8_t types[] = {
    sensor_msgs::msg::PointField::FLOAT32, sensor_msgs::msg::PointField::FLOAT32,
    sensor_msgs::msg::PointField::FLOAT32, sensor_msgs::msg::PointField::FLOAT32,
    sensor_msgs::msg::PointField::UINT16, sensor_msgs::msg::PointField::FLOAT32};
  for (size_t i = 0; i < message.fields.size(); ++i) {
    message.fields[i].name = names[i];
    message.fields[i].offset = offsets[i];
    message.fields[i].datatype = types[i];
    message.fields[i].count = 1;
  }
  message.point_step = point_step;
  message.is_bigendian = false;
  message.data.reserve(static_cast<size_t>(horizontal_count) * vertical_count * point_step);

  auto append_point = [&](double range, double intensity, int ring, double azimuth,
                          double elevation, double time_us) {
    const bool valid = std::isfinite(range) && range > min_range_ && range < max_range_ &&
      intensity >= min_intensity_;
    if (!valid && !organize_cloud_) {
      return;
    }
    const size_t offset = message.data.size();
    message.data.resize(offset + point_step, 0);
    float xyz[3] = {std::numeric_limits<float>::quiet_NaN(),
                    std::numeric_limits<float>::quiet_NaN(),
                    std::numeric_limits<float>::quiet_NaN()};
    float intensity_value = std::numeric_limits<float>::quiet_NaN();
    if (valid) {
      if (gaussian_noise_ != 0.0) {
        range += gaussian_noise_ * std::sqrt(-2.0 * std::log(std::max(1e-12, static_cast<double>(rand()) / RAND_MAX))) *
          std::cos(2.0 * M_PI * static_cast<double>(rand()) / RAND_MAX);
      }
      xyz[0] = static_cast<float>(range * std::cos(elevation) * std::cos(azimuth));
      xyz[1] = static_cast<float>(range * std::cos(elevation) * std::sin(azimuth));
      xyz[2] = static_cast<float>(range * std::sin(elevation));
      intensity_value = static_cast<float>(intensity);
    }
    std::memcpy(message.data.data() + offset + 0, &xyz[0], sizeof(float));
    std::memcpy(message.data.data() + offset + 4, &xyz[1], sizeof(float));
    std::memcpy(message.data.data() + offset + 8, &xyz[2], sizeof(float));
    std::memcpy(message.data.data() + offset + 12, &intensity_value, sizeof(float));
    const uint16_t ring_value = static_cast<uint16_t>(ring);
    std::memcpy(message.data.data() + offset + 16, &ring_value, sizeof(uint16_t));
    const float time_value = static_cast<float>(time_us);
    std::memcpy(message.data.data() + offset + 18, &time_value, sizeof(float));
  };

  for (int ring = 0; ring < vertical_count; ++ring) {
    const double elevation = vertical_min_angle + ring * vertical_step;
    for (int sample = 0; sample < horizontal_count; ++sample) {
      const unsigned int index = static_cast<unsigned int>(ring * horizontal_count + sample);
      append_point(parent_ray_sensor_->Range(index), parent_ray_sensor_->Retro(index), ring,
                   min_angle + sample * horizontal_step, elevation,
                   0.0);
    }
  }

  if (organize_cloud_) {
    message.width = horizontal_count;
    message.height = vertical_count;
    message.row_step = message.width * message.point_step;
    message.is_dense = false;
  } else {
    message.width = message.data.size() / message.point_step;
    message.height = 1;
    message.row_step = message.data.size();
    message.is_dense = true;
  }
  publisher_->publish(message);
}

void GazeboRosVelodyneLaser::OnNewRollingLaserScans()
{
  const int horizontal_count = parent_ray_sensor_->RangeCount();
  const int vertical_count = parent_ray_sensor_->VerticalRangeCount();
  if (horizontal_count <= 0 || vertical_count <= 0) {
    return;
  }

  const double min_angle = parent_ray_sensor_->AngleMin().Radian();
  const double max_angle = parent_ray_sensor_->AngleMax().Radian();
  const double vertical_min_angle = parent_ray_sensor_->VerticalAngleMin().Radian();
  const double vertical_max_angle = parent_ray_sensor_->VerticalAngleMax().Radian();
  const double horizontal_step = horizontal_count > 1 ?
    (max_angle - min_angle) / static_cast<double>(horizontal_count - 1) : 0.0;
  const double vertical_step = vertical_count > 1 ?
    (vertical_max_angle - vertical_min_angle) / static_cast<double>(vertical_count - 1) : 0.0;

  const double update_rate = parent_ray_sensor_->UpdateRate();
  const double scan_period = update_rate > 0.0 ? 1.0 / update_rate : 0.1;
  const double sample_time_scale = scan_period * 1.0e6 /
                                   static_cast<double>(horizontal_count);
  const common::Time measurement_stamp = parent_ray_sensor_->LastMeasurementTime();
  const double measurement_time = static_cast<double>(measurement_stamp.sec) +
    static_cast<double>(measurement_stamp.nsec) * 1.0e-9;
  const double scan_start_time = measurement_time - scan_period;

  constexpr uint32_t point_step = 22;
  sensor_msgs::msg::PointCloud2 message;
  message.header.frame_id = frame_name_;
  const double stamp_sec_floor = std::floor(scan_start_time);
  message.header.stamp.sec = static_cast<int32_t>(stamp_sec_floor);
  message.header.stamp.nanosec = static_cast<uint32_t>(std::llround(
    (scan_start_time - stamp_sec_floor) * 1.0e9));
  if (message.header.stamp.nanosec >= 1000000000U) {
    ++message.header.stamp.sec;
    message.header.stamp.nanosec -= 1000000000U;
  }
  message.fields.resize(6);
  const char * names[] = {"x", "y", "z", "intensity", "ring", "time"};
  const uint32_t offsets[] = {0, 4, 8, 12, 16, 18};
  const uint8_t types[] = {
    sensor_msgs::msg::PointField::FLOAT32, sensor_msgs::msg::PointField::FLOAT32,
    sensor_msgs::msg::PointField::FLOAT32, sensor_msgs::msg::PointField::FLOAT32,
    sensor_msgs::msg::PointField::UINT16, sensor_msgs::msg::PointField::FLOAT32};
  for (size_t i = 0; i < message.fields.size(); ++i) {
    message.fields[i].name = names[i];
    message.fields[i].offset = offsets[i];
    message.fields[i].datatype = types[i];
    message.fields[i].count = 1;
  }
  message.point_step = point_step;
  message.is_bigendian = false;
  message.data.reserve(static_cast<size_t>(horizontal_count) * vertical_count * point_step);

  auto append_point = [&](const ignition::math::Vector3d &point, double intensity, int ring,
                          double time_us, bool valid) {
      if (!valid && !organize_cloud_) {
        return;
      }
      const size_t offset = message.data.size();
      message.data.resize(offset + point_step, 0);
      float xyz[3] = {std::numeric_limits<float>::quiet_NaN(),
                      std::numeric_limits<float>::quiet_NaN(),
                      std::numeric_limits<float>::quiet_NaN()};
      float intensity_value = std::numeric_limits<float>::quiet_NaN();
      if (valid) {
        xyz[0] = static_cast<float>(point.X());
        xyz[1] = static_cast<float>(point.Y());
        xyz[2] = static_cast<float>(point.Z());
        intensity_value = static_cast<float>(intensity);
      }
      std::memcpy(message.data.data() + offset + 0, &xyz[0], sizeof(float));
      std::memcpy(message.data.data() + offset + 4, &xyz[1], sizeof(float));
      std::memcpy(message.data.data() + offset + 8, &xyz[2], sizeof(float));
      std::memcpy(message.data.data() + offset + 12, &intensity_value, sizeof(float));
      const uint16_t ring_value = static_cast<uint16_t>(ring);
      std::memcpy(message.data.data() + offset + 16, &ring_value, sizeof(uint16_t));
      const float time_value = static_cast<float>(time_us);
      std::memcpy(message.data.data() + offset + 18, &time_value, sizeof(float));
    };

  // RaySensor already gives us a physically ray-cast snapshot at the
  // measurement time. Reprojecting those static-world hit points through the
  // interpolated sensor pose gives a motion-consistent rolling scan without
  // running a second 23k-ray physics query for every frame.
  const ignition::math::Pose3d parent_pose_end = parent_link_->WorldPose();
  const ignition::math::Pose3d sensor_pose_end = parent_pose_end * sensor_pose_in_parent_;
  const ignition::math::Vector3d linear_velocity = parent_link_->WorldLinearVel();
  const ignition::math::Vector3d angular_velocity = parent_link_->WorldAngularVel();
  const double angular_speed = angular_velocity.Length();

  for (int ring = 0; ring < vertical_count; ++ring) {
    const double elevation = vertical_min_angle + ring * vertical_step;
    for (int sample = 0; sample < horizontal_count; ++sample) {
      const unsigned int index = static_cast<unsigned int>(ring * horizontal_count + sample);
      const double azimuth = min_angle + sample * horizontal_step;
      double range = parent_ray_sensor_->Range(index);
      const double intensity = parent_ray_sensor_->Retro(index);
      const bool valid = std::isfinite(range) && range > min_range_ && range < max_range_ &&
        intensity >= min_intensity_;
      ignition::math::Vector3d point_in_scan = ignition::math::Vector3d::Zero;

      if (valid) {
        if (gaussian_noise_ != 0.0) {
          range += gaussian_noise_ * std::sqrt(
            -2.0 * std::log(std::max(1e-12, static_cast<double>(rand()) / RAND_MAX))) *
            std::cos(2.0 * M_PI * static_cast<double>(rand()) / RAND_MAX);
        }
        const ignition::math::Vector3d direction(
          std::cos(elevation) * std::cos(azimuth),
          std::cos(elevation) * std::sin(azimuth),
          std::sin(elevation));
        const ignition::math::Vector3d point_in_end = range * direction;
        const ignition::math::Vector3d point_in_world = sensor_pose_end.Pos() +
          sensor_pose_end.Rot() * point_in_end;

        const double sample_time = sample * sample_time_scale * 1.0e-6;
        const double time_to_measurement = std::max(0.0, scan_period - sample_time);
        ignition::math::Pose3d parent_pose = parent_pose_end;
        parent_pose.Pos() -= linear_velocity * time_to_measurement;
        if (angular_speed > 1.0e-12) {
          const ignition::math::Quaterniond rotation_back(
            angular_velocity / angular_speed, -angular_speed * time_to_measurement);
          parent_pose.Rot() = rotation_back * parent_pose_end.Rot();
        }
        const ignition::math::Pose3d sensor_pose = parent_pose * sensor_pose_in_parent_;
        point_in_scan = sensor_pose.Rot().Inverse() * (point_in_world - sensor_pose.Pos());
      }

      append_point(point_in_scan, intensity, ring, sample * sample_time_scale, valid);
    }
  }

  if (organize_cloud_) {
    message.width = horizontal_count;
    message.height = vertical_count;
    message.row_step = message.width * message.point_step;
    message.is_dense = false;
  } else {
    message.width = message.data.size() / message.point_step;
    message.height = 1;
    message.row_step = message.data.size();
    message.is_dense = true;
  }
  publisher_->publish(message);
}
}  // namespace gazebo
