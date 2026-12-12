#include "ominav_control/diff_drive_kinematics.hpp"

#include <chrono>
#include <cmath>
#include <memory>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace ominav_control
{

class DiffDriveControllerNode : public rclcpp::Node
{
public:
  DiffDriveControllerNode()
  : Node("diff_drive_controller_node")
  {
    this->declare_parameter<double>("wheel_radius", 0.08);
    this->declare_parameter<double>("wheel_separation", 0.36);
    this->declare_parameter<double>("max_linear_vel", 0.60);
    this->declare_parameter<double>("max_angular_vel", 1.50);
    this->declare_parameter<double>("max_linear_accel", 1.20);
    this->declare_parameter<double>("max_angular_accel", 2.50);
    this->declare_parameter<double>("kp_linear", 0.25);
    this->declare_parameter<double>("kp_angular", 0.20);
    this->declare_parameter<double>("control_rate_hz", 50.0);

    ControlLimits limits{
      this->get_parameter("max_linear_vel").as_double(),
      this->get_parameter("max_angular_vel").as_double(),
      this->get_parameter("max_linear_accel").as_double(),
      this->get_parameter("max_angular_accel").as_double(),
    };
    kp_v_ = this->get_parameter("kp_linear").as_double();
    kp_w_ = this->get_parameter("kp_angular").as_double();
    const double rate_hz = this->get_parameter("control_rate_hz").as_double();

    kinematics_ = std::make_unique<DiffDriveKinematics>(
      this->get_parameter("wheel_radius").as_double(),
      this->get_parameter("wheel_separation").as_double(),
      limits);

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    wheel_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("/wheel_vel_cmd", 10);

    raw_cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel_raw", 10,
      std::bind(&DiffDriveControllerNode::on_raw_cmd, this, std::placeholders::_1));

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 20,
      std::bind(&DiffDriveControllerNode::on_odom, this, std::placeholders::_1));

    const auto period = std::chrono::duration<double>(1.0 / rate_hz);
    timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&DiffDriveControllerNode::control_step, this));

    last_step_time_ = this->now();
    RCLCPP_INFO(this->get_logger(), "OmniNav DiffDriveControllerNode started at %.1f Hz.", rate_hz);
  }

private:
  void on_raw_cmd(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    target_twist_.linear_x = msg->linear.x;
    target_twist_.angular_z = msg->angular.z;
    last_cmd_time_ = this->now();
    has_cmd_ = true;
  }

  void on_odom(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    measured_twist_.linear_x = msg->twist.twist.linear.x;
    measured_twist_.angular_z = msg->twist.twist.angular.z;
  }

  void control_step()
  {
    const auto now = this->now();
    const double dt = std::max(0.001, (now - last_step_time_).seconds());
    last_step_time_ = now;

    if (!has_cmd_) {
      return;
    }

    // Watchdog: zero target if no command received for >0.5s
    Twist2D desired = target_twist_;
    if ((now - last_cmd_time_).seconds() > 0.5) {
      desired = {0.0, 0.0};
    }

    // Rate & velocity limiting
    const Twist2D limited = kinematics_->apply_limits(desired, prev_cmd_twist_, dt);

    // Proportional velocity tracking feedback
    const double err_v = limited.linear_x - measured_twist_.linear_x;
    const double err_w = limited.angular_z - measured_twist_.angular_z;
    const Twist2D out{
      limited.linear_x + kp_v_ * err_v,
      limited.angular_z + kp_w_ * err_w
    };
    prev_cmd_twist_ = limited;

    geometry_msgs::msg::Twist cmd_msg;
    cmd_msg.linear.x = out.linear_x;
    cmd_msg.angular.z = out.angular_z;
    cmd_pub_->publish(cmd_msg);

    const auto wheels = kinematics_->inverse(out.linear_x, out.angular_z);
    std_msgs::msg::Float64MultiArray w_msg;
    w_msg.data = {wheels.left_rad_s, wheels.right_rad_s};
    wheel_pub_->publish(w_msg);
  }

  std::unique_ptr<DiffDriveKinematics> kinematics_;
  Twist2D target_twist_{0.0, 0.0};
  Twist2D prev_cmd_twist_{0.0, 0.0};
  Twist2D measured_twist_{0.0, 0.0};
  double kp_v_{0.25};
  double kp_w_{0.20};
  bool has_cmd_{false};
  rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_step_time_{0, 0, RCL_ROS_TIME};

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr wheel_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr raw_cmd_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace ominav_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ominav_control::DiffDriveControllerNode>());
  rclcpp::shutdown();
  return 0;
}
