#include <mbot_gazebo_plugins/GazeboRosKinematicImu.hpp>

#include <cmath>
#include <functional>

#include <gazebo/common/Events.hh>

namespace gazebo
{
GZ_REGISTER_MODEL_PLUGIN(GazeboRosKinematicImu)

void GazeboRosKinematicImu::Load(physics::ModelPtr model, sdf::ElementPtr sdf)
{
  model_ = model;
  node_ = gazebo_ros::Node::Get(sdf);
  if (!node_) {
    gzerr << "[GazeboRosKinematicImu] Unable to create ROS 2 node\n";
    return;
  }

  auto read_string = [&sdf](const std::string & name, const std::string & fallback) {
      return sdf->HasElement(name) ? sdf->Get<std::string>(name) : fallback;
    };
  auto read_double = [&sdf](const std::string & name, double fallback) {
      return sdf->HasElement(name) ? sdf->Get<double>(name) : fallback;
    };

  const std::string link_name = read_string("link", "base_footprint");
  link_ = model_->GetLink(link_name);
  if (!link_) {
    link_ = model_->GetLink("gimbal_yaw");
  }
  if (!link_ && !model_->GetLinks().empty()) {
    link_ = model_->GetLinks().front();
  }
  if (!link_) {
    gzerr << "[GazeboRosKinematicImu] Link not found: " << link_name << "\n";
    return;
  }

  if (sdf->HasElement("imu_pose")) {
    offset_ = sdf->Get<ignition::math::Pose3d>("imu_pose");
  }
  const std::string topic = read_string("topic", "/_sim/mid360_raw_imu");
  frame_id_ = read_string("frame_id", "livox_frame");
  const double rate = read_double("update_rate", 200.0);
  period_ = rate > 0.0 ? 1.0 / rate : 0.005;
  gravity_ = read_double("gravity", 9.81);
  accel_noise_ = read_double("accel_noise", 0.0);
  gyro_noise_ = read_double("gyro_noise", 0.0);

  imu_pub_ = node_->create_publisher<sensor_msgs::msg::Imu>(topic, rclcpp::SensorDataQoS());

  update_connection_ = event::Events::ConnectWorldUpdateEnd(
    std::bind(&GazeboRosKinematicImu::OnUpdate, this));

  RCLCPP_INFO(
    node_->get_logger(),
    "GazeboRosKinematicImu ready: link=%s topic=%s frame=%s (%.1f Hz)",
    link_->GetName().c_str(), topic.c_str(), frame_id_.c_str(), rate);
}

void GazeboRosKinematicImu::OnUpdate()
{
  if (!link_ || !model_) {
    return;
  }

  const double now = model_->GetWorld()->SimTime().Double();
  const auto pose = link_->WorldPose();
  const auto w = link_->WorldAngularVel();
  const auto r = pose.Rot().RotateVector(offset_.Pos());
  const auto vp = link_->WorldLinearVel() + w.Cross(r);

  if (!started_ || now < t0_) {
    started_ = true;
    t0_ = now;
    v0_ = vp;
    w_sum_ = ignition::math::Vector3d::Zero;
    w_count_ = 0;
    return;
  }

  w_sum_ += w;
  ++w_count_;
  const double T = now - t0_;
  if (T + 1e-9 < period_) {
    return;
  }

  const auto a = (vp - v0_) / T;
  const auto r_imu = pose.Rot() * offset_.Rot();
  ignition::math::Vector3d f = r_imu.RotateVectorReverse(a + ignition::math::Vector3d(0.0, 0.0, gravity_));
  ignition::math::Vector3d wi = r_imu.RotateVectorReverse(w_sum_ / static_cast<double>(w_count_));

  if (accel_noise_ > 0.0) {
    f += ignition::math::Vector3d(
      normal_dist_(rng_), normal_dist_(rng_), normal_dist_(rng_)) * accel_noise_;
  }
  if (gyro_noise_ > 0.0) {
    wi += ignition::math::Vector3d(
      normal_dist_(rng_), normal_dist_(rng_), normal_dist_(rng_)) * gyro_noise_;
  }

  sensor_msgs::msg::Imu msg;
  const double mid_t = t0_ + 0.5 * T;
  const int64_t stamp_ns = static_cast<int64_t>(std::llround(mid_t * 1e9));
  msg.header.stamp = rclcpp::Time(stamp_ns, RCL_ROS_TIME);
  msg.header.frame_id = frame_id_;
  msg.orientation.x = r_imu.X();
  msg.orientation.y = r_imu.Y();
  msg.orientation.z = r_imu.Z();
  msg.orientation.w = r_imu.W();
  msg.angular_velocity.x = wi.X();
  msg.angular_velocity.y = wi.Y();
  msg.angular_velocity.z = wi.Z();
  msg.linear_acceleration.x = f.X();
  msg.linear_acceleration.y = f.Y();
  msg.linear_acceleration.z = f.Z();
  imu_pub_->publish(msg);

  t0_ = now;
  v0_ = vp;
  w_sum_ = ignition::math::Vector3d::Zero;
  w_count_ = 0;
}

}  // namespace gazebo
