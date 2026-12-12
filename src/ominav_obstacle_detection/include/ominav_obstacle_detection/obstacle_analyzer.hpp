#pragma once

#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <vector>

namespace ominav_obstacle_detection
{

enum class SafetyState
{
  CLEAR,
  SLOWDOWN,
  STOP
};

struct ObstacleCluster
{
  double center_x{0.0};
  double center_y{0.0};
  double min_dist{0.0};
  std::size_t point_count{0};
};

inline std::string to_string(SafetyState s)
{
  switch (s) {
    case SafetyState::STOP: return "STOP";
    case SafetyState::SLOWDOWN: return "SLOWDOWN";
    default: return "CLEAR";
  }
}

inline SafetyState classify_corridor(
  const std::vector<float> & ranges,
  float angle_min,
  float angle_increment,
  float range_min,
  float range_max,
  double half_fov_rad,
  double stop_dist,
  double slowdown_dist,
  double & out_min_dist,
  std::vector<ObstacleCluster> & out_clusters)
{
  out_min_dist = std::numeric_limits<double>::infinity();
  out_clusters.clear();

  ObstacleCluster current;
  bool in_cluster = false;
  double sum_x = 0.0;
  double sum_y = 0.0;
  double prev_x = 0.0;
  double prev_y = 0.0;

  for (std::size_t i = 0; i < ranges.size(); ++i) {
    const float r = ranges[i];
    if (!std::isfinite(r) || r < range_min || r > range_max) {
      if (in_cluster) {
        current.center_x = sum_x / static_cast<double>(current.point_count);
        current.center_y = sum_y / static_cast<double>(current.point_count);
        out_clusters.push_back(current);
        in_cluster = false;
      }
      continue;
    }

    const double angle = static_cast<double>(angle_min) + static_cast<double>(i) * static_cast<double>(angle_increment);
    if (std::abs(angle) <= half_fov_rad && static_cast<double>(r) < out_min_dist) {
      out_min_dist = static_cast<double>(r);
    }

    if (static_cast<double>(r) <= slowdown_dist * 1.5) {
      const double x = static_cast<double>(r) * std::cos(angle);
      const double y = static_cast<double>(r) * std::sin(angle);
      if (!in_cluster) {
        in_cluster = true;
        current = ObstacleCluster{x, y, static_cast<double>(r), 1};
        sum_x = x;
        sum_y = y;
      } else if (std::hypot(x - prev_x, y - prev_y) < 0.25) {
        sum_x += x;
        sum_y += y;
        ++current.point_count;
        if (static_cast<double>(r) < current.min_dist) {
          current.min_dist = static_cast<double>(r);
        }
      } else {
        current.center_x = sum_x / static_cast<double>(current.point_count);
        current.center_y = sum_y / static_cast<double>(current.point_count);
        out_clusters.push_back(current);
        current = ObstacleCluster{x, y, static_cast<double>(r), 1};
        sum_x = x;
        sum_y = y;
      }
      prev_x = x;
      prev_y = y;
    } else if (in_cluster) {
      current.center_x = sum_x / static_cast<double>(current.point_count);
      current.center_y = sum_y / static_cast<double>(current.point_count);
      out_clusters.push_back(current);
      in_cluster = false;
    }
  }

  if (in_cluster) {
    current.center_x = sum_x / static_cast<double>(current.point_count);
    current.center_y = sum_y / static_cast<double>(current.point_count);
    out_clusters.push_back(current);
  }

  if (out_min_dist <= stop_dist) {
    return SafetyState::STOP;
  }
  if (out_min_dist <= slowdown_dist) {
    return SafetyState::SLOWDOWN;
  }
  return SafetyState::CLEAR;
}

}  // namespace ominav_obstacle_detection
