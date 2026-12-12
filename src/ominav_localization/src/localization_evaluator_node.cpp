#include <cmath>
#include <fstream>
#include <iomanip>
#include <memory>
#include <string>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

namespace ominav_localization
{

inline double yaw_from_quat(double x, double y, double z, double w)
{
  const double siny_cosp = 2.0 * (w * z + x * y);
  const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
  return std::atan2(siny_cosp, cosy_cosp);
}

inline double normalize_angle(double a)
{
  while (a > M_PI) { a -= 2.0 * M_PI; }
  while (a < -M_PI) { a += 2.0 * M_PI; }
  return a;
}

class LocalizationEvaluatorNode : public rclcpp::Node
{
public:
  LocalizationEvaluatorNode()
  : Node("localization_evaluator_node")
  {
    this->declare_parameter<std::string>("csv_path", "");
    csv_path_ = this->get_parameter("csv_path").as_string();
    if (!csv_path_.empty()) {
      csv_file_.open(csv_path_, std::ios::out | std::ios::trunc);
      if (csv_file_.is_open()) {
        csv_file_ << "stamp_sec,raw_x,raw_y,raw_yaw,ekf_x,ekf_y,ekf_yaw,pos_diff_m,yaw_diff_rad\n";
      }
    }

    raw_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 20,
      std::bind(&LocalizationEvaluatorNode::on_raw, this, std::placeholders::_1));

    ekf_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odometry/filtered", 20,
      std::bind(&LocalizationEvaluatorNode::on_ekf, this, std::placeholders::_1));

    timer_ = this->create_wall_timer(
      std::chrono::seconds(2),
      std::bind(&LocalizationEvaluatorNode::log_summary, this));
  }

  ~LocalizationEvaluatorNode() override
  {
    if (csv_file_.is_open()) {
      csv_file_.close();
    }
  }

private:
  void on_raw(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    last_raw_ = *msg;
    has_raw_ = true;
  }

  void on_ekf(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    last_ekf_ = *msg;
    has_ekf_ = true;
    if (!has_raw_) {
      return;
    }

    const double rx = last_raw_.pose.pose.position.x;
    const double ry = last_raw_.pose.pose.position.y;
    const auto & rq = last_raw_.pose.pose.orientation;
    const double ryaw = yaw_from_quat(rq.x, rq.y, rq.z, rq.w);

    const double ex = last_ekf_.pose.pose.position.x;
    const double ey = last_ekf_.pose.pose.position.y;
    const auto & eq = last_ekf_.pose.pose.orientation;
    const double eyaw = yaw_from_quat(eq.x, eq.y, eq.z, eq.w);

    last_pos_diff_ = std::hypot(ex - rx, ey - ry);
    last_yaw_diff_ = std::abs(normalize_angle(eyaw - ryaw));
    ++sample_count_;
    sum_pos_diff_ += last_pos_diff_;
    sum_yaw_diff_ += last_yaw_diff_;

    if (csv_file_.is_open()) {
      csv_file_ << std::fixed << std::setprecision(4)
                << rclcpp::Time(msg->header.stamp).seconds() << ","
                << rx << "," << ry << "," << ryaw << ","
                << ex << "," << ey << "," << eyaw << ","
                << last_pos_diff_ << "," << last_yaw_diff_ << "\n";
    }
  }

  void log_summary()
  {
    if (!has_raw_ || !has_ekf_ || sample_count_ == 0) {
      return;
    }
    RCLCPP_INFO(
      this->get_logger(),
      "EKF vs Raw Odom (%zu samples): mean_pos_diff=%.4f m, mean_yaw_diff=%.4f rad",
      sample_count_,
      sum_pos_diff_ / static_cast<double>(sample_count_),
      sum_yaw_diff_ / static_cast<double>(sample_count_));
  }

  nav_msgs::msg::Odometry last_raw_, last_ekf_;
  bool has_raw_{false}, has_ekf_{false};
  double last_pos_diff_{0.0}, last_yaw_diff_{0.0};
  double sum_pos_diff_{0.0}, sum_yaw_diff_{0.0};
  std::size_t sample_count_{0};
  std::string csv_path_;
  std::ofstream csv_file_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr raw_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ekf_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace ominav_localization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ominav_localization::LocalizationEvaluatorNode>());
  rclcpp::shutdown();
  return 0;
}
