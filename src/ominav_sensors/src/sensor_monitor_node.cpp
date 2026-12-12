#include "ominav_sensors/sensor_validator.hpp"

#include <chrono>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace ominav_sensors
{

struct TopicHealth
{
  std::size_t msg_count{0};
  std::size_t timestamp_errors{0};
  double last_stamp_sec{-1.0};
  double last_rx_sec{-1.0};
  double freq_hz{0.0};
};

class SensorMonitorNode : public rclcpp::Node
{
public:
  SensorMonitorNode()
  : Node("sensor_monitor_node")
  {
    this->declare_parameter<double>("stale_timeout_sec", 2.0);
    stale_timeout_sec_ = this->get_parameter("stale_timeout_sec").as_double();

    scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>("/scan_filtered", 10);
    diag_pub_ = this->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      std::bind(&SensorMonitorNode::on_scan, this, std::placeholders::_1));

    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      "/imu/data", rclcpp::SensorDataQoS(),
      std::bind(&SensorMonitorNode::on_imu, this, std::placeholders::_1));

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 20,
      std::bind(&SensorMonitorNode::on_odom, this, std::placeholders::_1));

    cam_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      "/camera/image_raw", rclcpp::SensorDataQoS(),
      std::bind(&SensorMonitorNode::on_camera, this, std::placeholders::_1));

    diag_timer_ = this->create_wall_timer(
      std::chrono::seconds(1),
      std::bind(&SensorMonitorNode::publish_diagnostics, this));

    RCLCPP_INFO(this->get_logger(), "OmniNav SensorMonitorNode started.");
  }

private:
  void update_health(TopicHealth & h, const rclcpp::Time & msg_stamp)
  {
    const double stamp_s = msg_stamp.seconds();
    const double now_s = this->now().seconds();

    if (h.last_stamp_sec > 0.0 && stamp_s < h.last_stamp_sec) {
      ++h.timestamp_errors;
    }
    if (h.last_rx_sec > 0.0 && (now_s - h.last_rx_sec) > 1e-5) {
      const double inst_hz = 1.0 / (now_s - h.last_rx_sec);
      h.freq_hz = (h.msg_count == 0) ? inst_hz : (0.85 * h.freq_hz + 0.15 * inst_hz);
    }
    h.last_stamp_sec = stamp_s;
    h.last_rx_sec = now_s;
    ++h.msg_count;
  }

  void on_scan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    update_health(scan_health_, rclcpp::Time(msg->header.stamp));
    last_scan_stats_ = analyze_scan(msg->ranges, msg->range_min, msg->range_max);
    scan_min_range_stats_.push(last_scan_stats_.min_range);

    auto filtered = *msg;
    for (auto & r : filtered.ranges) {
      if (!std::isfinite(r) || r < msg->range_min || r > msg->range_max) {
        r = std::numeric_limits<float>::infinity();
      }
    }
    scan_pub_->publish(filtered);
  }

  void on_imu(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    update_health(imu_health_, rclcpp::Time(msg->header.stamp));
    const bool quat_ok = is_valid_quaternion(
      msg->orientation.x, msg->orientation.y, msg->orientation.z, msg->orientation.w);
    if (!quat_ok) {
      ++imu_invalid_count_;
    }
    imu_gz_stats_.push(msg->angular_velocity.z);
    imu_ax_stats_.push(msg->linear_acceleration.x);
  }

  void on_odom(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    update_health(odom_health_, rclcpp::Time(msg->header.stamp));
    const auto & p = msg->pose.pose.position;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      ++odom_invalid_count_;
    }
    last_odom_speed_ = std::hypot(msg->twist.twist.linear.x, msg->twist.twist.linear.y);
  }

  void on_camera(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    update_health(cam_health_, rclcpp::Time(msg->header.stamp));
    cam_valid_ = (msg->width > 0 && msg->height > 0 && !msg->data.empty());
  }

  static diagnostic_msgs::msg::KeyValue kv(const std::string & k, const std::string & v)
  {
    diagnostic_msgs::msg::KeyValue item;
    item.key = k;
    item.value = v;
    return item;
  }

  static std::string fmt(double v, int prec = 3)
  {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(prec) << v;
    return oss.str();
  }

  diagnostic_msgs::msg::DiagnosticStatus make_status(
    const std::string & name, const TopicHealth & h, bool extra_ok,
    const std::vector<diagnostic_msgs::msg::KeyValue> & kvs)
  {
    diagnostic_msgs::msg::DiagnosticStatus st;
    st.name = name;
    st.hardware_id = "ominav_bot";

    const double age = (h.last_rx_sec > 0.0) ? (this->now().seconds() - h.last_rx_sec) : 999.0;
    if (h.msg_count == 0 || age > stale_timeout_sec_) {
      st.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      st.message = (h.msg_count == 0) ? "No messages received" : "Sensor stream stale";
    } else if (!extra_ok || h.timestamp_errors > 0) {
      st.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      st.message = "Degraded sensor data or timestamp jump";
    } else {
      st.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      st.message = "OK";
    }

    st.values.push_back(kv("msg_count", std::to_string(h.msg_count)));
    st.values.push_back(kv("freq_hz", fmt(h.freq_hz, 2)));
    st.values.push_back(kv("timestamp_errors", std::to_string(h.timestamp_errors)));
    for (const auto & item : kvs) {
      st.values.push_back(item);
    }
    return st;
  }

  void publish_diagnostics()
  {
    diagnostic_msgs::msg::DiagnosticArray arr;
    arr.header.stamp = this->now();

    arr.status.push_back(make_status(
      "ominav/lidar", scan_health_, last_scan_stats_.valid_ratio > 0.5,
      {
        kv("valid_ratio", fmt(last_scan_stats_.valid_ratio, 3)),
        kv("min_range_m", fmt(last_scan_stats_.min_range, 3)),
        kv("min_range_noise_std", fmt(scan_min_range_stats_.stddev(), 4))
      }));

    arr.status.push_back(make_status(
      "ominav/imu", imu_health_, imu_invalid_count_ == 0,
      {
        kv("invalid_quaternions", std::to_string(imu_invalid_count_)),
        kv("gyro_z_std_rad_s", fmt(imu_gz_stats_.stddev(), 5)),
        kv("accel_x_std_m_s2", fmt(imu_ax_stats_.stddev(), 4))
      }));

    arr.status.push_back(make_status(
      "ominav/odom", odom_health_, odom_invalid_count_ == 0,
      {
        kv("invalid_poses", std::to_string(odom_invalid_count_)),
        kv("speed_m_s", fmt(last_odom_speed_, 3))
      }));

    arr.status.push_back(make_status(
      "ominav/camera", cam_health_, cam_valid_,
      {kv("frame_valid", cam_valid_ ? "true" : "false")}));

    diag_pub_->publish(arr);
  }

  double stale_timeout_sec_{2.0};
  TopicHealth scan_health_, imu_health_, odom_health_, cam_health_;
  ScanStats last_scan_stats_;
  RollingStats scan_min_range_stats_{30};
  RollingStats imu_gz_stats_{100};
  RollingStats imu_ax_stats_{100};
  std::size_t imu_invalid_count_{0};
  std::size_t odom_invalid_count_{0};
  double last_odom_speed_{0.0};
  bool cam_valid_{false};

  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr cam_sub_;
  rclcpp::TimerBase::SharedPtr diag_timer_;
};

}  // namespace ominav_sensors

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ominav_sensors::SensorMonitorNode>());
  rclcpp::shutdown();
  return 0;
}
