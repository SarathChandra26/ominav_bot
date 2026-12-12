#include "ominav_obstacle_detection/obstacle_analyzer.hpp"

#include <limits>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace ominav_obstacle_detection
{

class ObstacleDetectorNode : public rclcpp::Node
{
public:
  ObstacleDetectorNode()
  : Node("obstacle_detector_node")
  {
    this->declare_parameter<double>("half_fov_rad", 0.65);
    this->declare_parameter<double>("stop_distance_m", 0.50);
    this->declare_parameter<double>("slowdown_distance_m", 1.20);

    half_fov_rad_ = this->get_parameter("half_fov_rad").as_double();
    stop_dist_ = this->get_parameter("stop_distance_m").as_double();
    slowdown_dist_ = this->get_parameter("slowdown_distance_m").as_double();

    state_pub_ = this->create_publisher<std_msgs::msg::String>("/ominav/safety_state", 10);
    dist_pub_ = this->create_publisher<std_msgs::msg::Float32>("/ominav/closest_obstacle_dist", 10);
    marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/ominav/obstacle_markers", 10);

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      std::bind(&ObstacleDetectorNode::on_scan, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "OmniNav ObstacleDetectorNode started.");
  }

private:
  void on_scan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    double min_dist = std::numeric_limits<double>::infinity();
    std::vector<ObstacleCluster> clusters;
    const SafetyState state = classify_corridor(
      msg->ranges, msg->angle_min, msg->angle_increment,
      msg->range_min, msg->range_max,
      half_fov_rad_, stop_dist_, slowdown_dist_,
      min_dist, clusters);

    std_msgs::msg::String state_msg;
    state_msg.data = to_string(state);
    state_pub_->publish(state_msg);

    std_msgs::msg::Float32 dist_msg;
    dist_msg.data = std::isfinite(min_dist) ? static_cast<float>(min_dist) : -1.0f;
    dist_pub_->publish(dist_msg);

    visualization_msgs::msg::MarkerArray arr;
    visualization_msgs::msg::Marker clear_marker;
    clear_marker.header = msg->header;
    clear_marker.ns = "obstacles";
    clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
    arr.markers.push_back(clear_marker);

    int id = 0;
    for (const auto & c : clusters) {
      if (c.point_count < 2) {
        continue;
      }
      visualization_msgs::msg::Marker m;
      m.header = msg->header;
      m.ns = "obstacles";
      m.id = id++;
      m.type = visualization_msgs::msg::Marker::SPHERE;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.pose.position.x = c.center_x;
      m.pose.position.y = c.center_y;
      m.pose.position.z = 0.1;
      m.pose.orientation.w = 1.0;
      m.scale.x = 0.22;
      m.scale.y = 0.22;
      m.scale.z = 0.22;
      m.color.a = 0.85f;
      if (c.min_dist <= stop_dist_) {
        m.color.r = 1.0f; m.color.g = 0.1f; m.color.b = 0.1f;
      } else if (c.min_dist <= slowdown_dist_) {
        m.color.r = 1.0f; m.color.g = 0.7f; m.color.b = 0.1f;
      } else {
        m.color.r = 0.2f; m.color.g = 0.8f; m.color.b = 0.2f;
      }
      arr.markers.push_back(m);
    }
    marker_pub_->publish(arr);
  }

  double half_fov_rad_{0.65};
  double stop_dist_{0.50};
  double slowdown_dist_{1.20};

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr dist_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
};

}  // namespace ominav_obstacle_detection

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ominav_obstacle_detection::ObstacleDetectorNode>());
  rclcpp::shutdown();
  return 0;
}
