// ===========================================================================
// Livox Mid-360 仿真节点（稠密球面点云 -> 真机同构非重复花瓣点云 + 200 Hz IMU）
// 移植自 WUST-RM/wust_nav_sim (sim_livox.cpp)，适配 Gazebo Classic 11。
//   - 输入：/_sim/mid360_raw_points (PointCloud2), /_sim/mid360_raw_imu (Imu, m/s^2)
//   - 输出：/livox/lidar (PointCloud2: x/y/z/intensity[f32]/timestamp[f64, 秒], frame=livox_frame)
//           /livox/imu   (Imu: 200 Hz, 单位 g, frame=livox_frame)
// ===========================================================================
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <random>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

class LivoxMid360SimNode : public rclcpp::Node
{
public:
  LivoxMid360SimNode() : Node("livox_mid360_sim_node"), rng_(42)
  {
    const auto in_cloud = declare_parameter<std::string>(
      "input_lidar_topic", "/_sim/mid360_raw_points");
    const auto in_imu = declare_parameter<std::string>(
      "input_imu_topic", "/_sim/mid360_raw_imu");
    const auto out_cloud = declare_parameter<std::string>("lidar_topic", "/livox/lidar");
    const auto out_imu = declare_parameter<std::string>("imu_topic", "/livox/imu");
    lidar_frame_ = declare_parameter<std::string>("lidar_frame", "livox_frame");
    imu_frame_ = declare_parameter<std::string>("imu_frame", "livox_frame");

    scan_mode_ = declare_parameter<std::string>("scan_mode", "non_repetitive");
    point_rate_ = declare_parameter<int>("point_rate", 200000);
    frame_rate_ = declare_parameter<double>("frame_rate", 10.0);
    fov_v_min_rad_ = declare_parameter<double>("fov_v_min_deg", -7.0) * M_PI / 180.0;
    fov_v_max_rad_ = declare_parameter<double>("fov_v_max_deg", 52.0) * M_PI / 180.0;
    min_range_ = declare_parameter<double>("min_range", 0.45);
    max_range_ = declare_parameter<double>("max_range", 40.0);
    self_filter_enabled_ = declare_parameter<bool>("self_filter_enabled", true);
    self_filter_min_ = declare_parameter<std::vector<double>>(
      "self_filter_min", {-0.42, -0.42, -0.106});
    self_filter_max_ = declare_parameter<std::vector<double>>(
      "self_filter_max", {0.42, 0.42, 0.454});
    const auto lidar_xyz = declare_parameter<std::vector<double>>(
      "lidar_in_body_xyz", {0.121838, -0.123734, 0.105});
    const auto lidar_rpy = declare_parameter<std::vector<double>>(
      "lidar_in_body_rpy", {0.67, 0.0, 0.78});
    if (self_filter_min_.size() != 3 || self_filter_max_.size() != 3 ||
      lidar_xyz.size() != 3 || lidar_rpy.size() != 3)
    {
      self_filter_enabled_ = false;
      RCLCPP_WARN(get_logger(), "self_filter / lidar_in_body 参数长度不为 3，已关闭自车盒过滤");
    } else {
      initBodyTransform(lidar_xyz, lidar_rpy);
    }
    range_noise_std_ = declare_parameter<double>("range_noise_std", 0.02);
    near_range_noise_std_ = declare_parameter<double>("near_range_noise_std", 0.03);
    angle_noise_rad_ = declare_parameter<double>("angle_noise_deg", 0.10) * M_PI / 180.0;
    grid_h_ = std::max(64, static_cast<int>(declare_parameter<int>("grid_h", 720)));
    grid_v_ = std::max(16, static_cast<int>(declare_parameter<int>("grid_v", 48)));
    scan_period_ = declare_parameter<double>("point_time_spread", 0.0);
    acc_scale_ = declare_parameter<double>("acc_scale", 9.81);

    range_grid_.assign(
      static_cast<size_t>(grid_h_) * grid_v_, std::numeric_limits<float>::quiet_NaN());

    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(out_cloud, rclcpp::SensorDataQoS());
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(out_imu, rclcpp::SensorDataQoS());
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      in_cloud, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { onCloud(*m); });
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      in_imu, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr m) { onImu(*m); });

    RCLCPP_INFO(
      get_logger(),
      "Mid-360 仿真启动: %s -> %s [%s], mode=%s, %d pts/s @ %.1f Hz, grid=%dx%d, "
      "range=[%.2f, %.1f]m, self_filter=%s, IMU %s -> %s [%s]",
      in_cloud.c_str(), out_cloud.c_str(), lidar_frame_.c_str(), scan_mode_.c_str(),
      point_rate_, frame_rate_, grid_h_, grid_v_, min_range_, max_range_,
      self_filter_enabled_ ? "ON" : "OFF",
      in_imu.c_str(), out_imu.c_str(), imu_frame_.c_str());
  }

private:
  void initBodyTransform(const std::vector<double> & xyz, const std::vector<double> & rpy)
  {
    const double cr = std::cos(rpy[0]), sr = std::sin(rpy[0]);
    const double cp = std::cos(rpy[1]), sp = std::sin(rpy[1]);
    const double cy = std::cos(rpy[2]), sy = std::sin(rpy[2]);
    R_bl_[0] = cy * cp;  R_bl_[1] = cy * sp * sr - sy * cr;  R_bl_[2] = cy * sp * cr + sy * sr;
    R_bl_[3] = sy * cp;  R_bl_[4] = sy * sp * sr + cy * cr;  R_bl_[5] = sy * sp * cr - cy * sr;
    R_bl_[6] = -sp;      R_bl_[7] = cp * sr;                 R_bl_[8] = cp * cr;
    // ray 传感器光学中心在 livox_frame +Z 方向 0.03 m 处
    t_bl_[0] = xyz[0] + R_bl_[2] * 0.03;
    t_bl_[1] = xyz[1] + R_bl_[5] * 0.03;
    t_bl_[2] = xyz[2] + R_bl_[8] * 0.03;
  }

  bool isSelfPoint(double x, double y, double z) const
  {
    if (!self_filter_enabled_) return false;
    const double bx = t_bl_[0] + R_bl_[0] * x + R_bl_[1] * y + R_bl_[2] * z;
    const double by = t_bl_[1] + R_bl_[3] * x + R_bl_[4] * y + R_bl_[5] * z;
    const double bz = t_bl_[2] + R_bl_[6] * x + R_bl_[7] * y + R_bl_[8] * z;
    return bx >= self_filter_min_[0] && bx <= self_filter_max_[0] &&
           by >= self_filter_min_[1] && by <= self_filter_max_[1] &&
           bz >= self_filter_min_[2] && bz <= self_filter_max_[2];
  }

  static int offsetOf(const sensor_msgs::msg::PointCloud2 & m, const char * name)
  {
    for (const auto & f : m.fields) {
      if (f.name == name && f.datatype == sensor_msgs::msg::PointField::FLOAT32) {
        return static_cast<int>(f.offset);
      }
    }
    return -1;
  }

  static float computeIntensity(double range, float raw_inten)
  {
    if (raw_inten > 1e-3f) return raw_inten;
    const double val = 255.0 / (1.0 + 0.08 * range * range);
    return static_cast<float>(std::clamp(val, 10.0, 255.0));
  }

  sensor_msgs::msg::PointCloud2 makeCloudHeader(
    const builtin_interfaces::msg::Time & stamp, size_t max_pts) const
  {
    sensor_msgs::msg::PointCloud2 out;
    out.header.stamp = stamp;
    out.header.frame_id = lidar_frame_;
    out.height = 1;
    out.is_bigendian = false;
    out.is_dense = true;
    out.point_step = 24;
    const char * names[] = {"x", "y", "z", "intensity", "timestamp"};
    out.fields.reserve(5);
    for (int k = 0; k < 5; ++k) {
      sensor_msgs::msg::PointField f;
      f.name = names[k];
      f.offset = 4 * k;
      f.datatype = k < 4 ? sensor_msgs::msg::PointField::FLOAT32
                         : sensor_msgs::msg::PointField::FLOAT64;
      f.count = 1;
      out.fields.push_back(f);
    }
    out.data.resize(max_pts * out.point_step);
    return out;
  }

  void onCloud(const sensor_msgs::msg::PointCloud2 & in)
  {
    const int ox = offsetOf(in, "x"), oy = offsetOf(in, "y"), oz = offsetOf(in, "z");
    const int oi = offsetOf(in, "intensity");
    if (ox < 0 || oy < 0 || oz < 0) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "输入点云没有 float32 的 x/y/z 字段");
      return;
    }
    const double t0 = rclcpp::Time(in.header.stamp).seconds();
    const size_t n = static_cast<size_t>(in.width) * in.height;
    const double min_r2 = min_range_ * min_range_;
    const double max_r2 = max_range_ * max_range_;

    if (scan_mode_ == "uniform") {
      auto out = makeCloudHeader(in.header.stamp, n);
      size_t kept = 0;
      for (size_t i = 0; i < n; ++i) {
        const uint8_t * p = in.data.data() + i * in.point_step;
        float x, y, z, inten = 0.f;
        std::memcpy(&x, p + ox, 4);
        std::memcpy(&y, p + oy, 4);
        std::memcpy(&z, p + oz, 4);
        if (oi >= 0) std::memcpy(&inten, p + oi, 4);
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;
        const double r2 = static_cast<double>(x) * x + static_cast<double>(y) * y +
          static_cast<double>(z) * z;
        if (r2 < min_r2 || r2 > max_r2) continue;
        if (isSelfPoint(x, y, z)) continue;
        const double r = std::sqrt(r2);
        double az = std::atan2(y, x);
        if (az < 0.0) az += 2.0 * M_PI;
        const float intensity = computeIntensity(r, inten);
        const double ts = t0 + scan_period_ * az / (2.0 * M_PI);
        uint8_t * q = out.data.data() + kept * out.point_step;
        std::memcpy(q + 0, &x, 4);
        std::memcpy(q + 4, &y, 4);
        std::memcpy(q + 8, &z, 4);
        std::memcpy(q + 12, &intensity, 4);
        std::memcpy(q + 16, &ts, 8);
        ++kept;
      }
      out.width = static_cast<uint32_t>(kept);
      out.row_step = out.width * out.point_step;
      out.data.resize(out.row_step);
      cloud_pub_->publish(out);
      return;
    }

    std::fill(range_grid_.begin(), range_grid_.end(), std::numeric_limits<float>::quiet_NaN());
    const double inv_two_pi = 1.0 / (2.0 * M_PI);
    const double fov_v_span = std::max(1e-6, fov_v_max_rad_ - fov_v_min_rad_);
    const double inv_fov_v = 1.0 / fov_v_span;

    for (size_t i = 0; i < n; ++i) {
      const uint8_t * p = in.data.data() + i * in.point_step;
      float x, y, z;
      std::memcpy(&x, p + ox, 4);
      std::memcpy(&y, p + oy, 4);
      std::memcpy(&z, p + oz, 4);
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;
      const double xy2 = static_cast<double>(x) * x + static_cast<double>(y) * y;
      const double r2 = xy2 + static_cast<double>(z) * z;
      if (r2 < min_r2 || r2 > max_r2) continue;
      if (isSelfPoint(x, y, z)) continue;

      const double r = std::sqrt(r2);
      double az = std::atan2(static_cast<double>(y), static_cast<double>(x));
      if (az < 0.0) az += 2.0 * M_PI;
      const double el = std::atan2(static_cast<double>(z), std::sqrt(xy2));

      int hi = std::clamp(static_cast<int>(std::floor(az * inv_two_pi * grid_h_)), 0, grid_h_ - 1);
      const int vi = static_cast<int>(std::floor((el - fov_v_min_rad_) * inv_fov_v * grid_v_));
      if (vi < 0 || vi >= grid_v_) continue;

      float & cell = range_grid_[static_cast<size_t>(vi) * grid_h_ + hi];
      if (!std::isfinite(cell) || static_cast<float>(r) < cell) {
        cell = static_cast<float>(r);
      }
    }

    const size_t rays_per_frame = static_cast<size_t>(
      std::max(1000.0, std::round(static_cast<double>(point_rate_) / std::max(1.0, frame_rate_))));
    const double frame_dt = 1.0 / std::max(1.0, frame_rate_);
    const double frame_start_t = static_cast<double>(frame_index_++) * frame_dt;

    constexpr double kTwoPi = 2.0 * M_PI;
    constexpr double kF_az = 27.3;
    constexpr double kF_el = 27.3 * 0.6180339887498949;
    constexpr double kF_beat = 3.71;

    auto out = makeCloudHeader(in.header.stamp, rays_per_frame);
    size_t kept = 0;

    for (size_t i = 0; i < rays_per_frame; ++i) {
      const double frac = static_cast<double>(i) / static_cast<double>(rays_per_frame);
      const double t_scan = frame_start_t + frac * frame_dt;
      const int ch = static_cast<int>(i & 3U);
      const double ch_phase = (0.5 * M_PI) * static_cast<double>(ch);

      double az = std::fmod(
        kTwoPi * kF_az * t_scan + ch_phase + 0.35 * std::sin(kTwoPi * kF_beat * t_scan),
        kTwoPi);
      if (az < 0.0) az += kTwoPi;

      const double el_wave = 0.5 + 0.5 * std::sin(
        kTwoPi * kF_el * t_scan + ch_phase + 0.25 * std::cos(kTwoPi * kF_beat * t_scan));
      const double el = fov_v_min_rad_ + el_wave * fov_v_span;

      const int hi = std::clamp(static_cast<int>(std::floor(az * inv_two_pi * grid_h_)), 0, grid_h_ - 1);
      const int vi = std::clamp(static_cast<int>(std::floor((el - fov_v_min_rad_) * inv_fov_v * grid_v_)), 0, grid_v_ - 1);

      float r_val = range_grid_[static_cast<size_t>(vi) * grid_h_ + hi];
      if (!std::isfinite(r_val)) {
        const int hi_next = (hi + 1) % grid_h_;
        r_val = range_grid_[static_cast<size_t>(vi) * grid_h_ + hi_next];
      }
      if (!std::isfinite(r_val)) continue;

      const double r_sigma = (r_val < 0.2f) ? near_range_noise_std_ : range_noise_std_;
      const double r_noisy = static_cast<double>(r_val) + normal_dist_(rng_) * r_sigma;
      if (r_noisy < min_range_ || r_noisy > max_range_) continue;

      const double az_noisy = az + normal_dist_(rng_) * angle_noise_rad_;
      const double el_noisy = el + normal_dist_(rng_) * angle_noise_rad_;
      const double cos_el = std::cos(el_noisy);
      const float x = static_cast<float>(r_noisy * cos_el * std::cos(az_noisy));
      const float y = static_cast<float>(r_noisy * cos_el * std::sin(az_noisy));
      const float z = static_cast<float>(r_noisy * std::sin(el_noisy));
      if (isSelfPoint(x, y, z)) continue;
      const float intensity = computeIntensity(r_noisy, 0.0f);
      const double ts = t0 + scan_period_ * frac;

      uint8_t * q = out.data.data() + kept * out.point_step;
      std::memcpy(q + 0, &x, 4);
      std::memcpy(q + 4, &y, 4);
      std::memcpy(q + 8, &z, 4);
      std::memcpy(q + 12, &intensity, 4);
      std::memcpy(q + 16, &ts, 8);
      ++kept;
    }

    out.width = static_cast<uint32_t>(kept);
    out.row_step = out.width * out.point_step;
    out.data.resize(out.row_step);
    cloud_pub_->publish(out);
  }

  void onImu(const sensor_msgs::msg::Imu & in)
  {
    sensor_msgs::msg::Imu out = in;
    out.header.frame_id = imu_frame_;
    out.linear_acceleration.x /= acc_scale_;
    out.linear_acceleration.y /= acc_scale_;
    out.linear_acceleration.z /= acc_scale_;
    imu_pub_->publish(out);
  }

  std::string lidar_frame_, imu_frame_, scan_mode_;
  int point_rate_{200000};
  double frame_rate_{10.0};
  double fov_v_min_rad_{-7.0 * M_PI / 180.0};
  double fov_v_max_rad_{52.0 * M_PI / 180.0};
  double min_range_{0.45}, max_range_{40.0};
  bool self_filter_enabled_{true};
  std::vector<double> self_filter_min_{-0.42, -0.42, -0.106};
  std::vector<double> self_filter_max_{0.42, 0.42, 0.454};
  double R_bl_[9]{1, 0, 0, 0, 1, 0, 0, 0, 1};
  double t_bl_[3]{0, 0, 0};
  double range_noise_std_{0.02}, near_range_noise_std_{0.03}, angle_noise_rad_{0.10 * M_PI / 180.0};
  int grid_h_{720}, grid_v_{48};
  double scan_period_{0.0}, acc_scale_{9.81};
  uint64_t frame_index_{0};
  std::vector<float> range_grid_;
  std::mt19937 rng_;
  std::normal_distribution<double> normal_dist_{0.0, 1.0};

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LivoxMid360SimNode>());
  rclcpp::shutdown();
  return 0;
}
