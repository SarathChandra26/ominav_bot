#pragma once

#include <cmath>
#include <cstddef>
#include <deque>
#include <numeric>
#include <vector>

namespace ominav_sensors
{

struct ScanStats
{
  std::size_t total_beams{0};
  std::size_t valid_beams{0};
  std::size_t invalid_beams{0};
  double min_range{0.0};
  double mean_range{0.0};
  double valid_ratio{0.0};
};

class RollingStats
{
public:
  explicit RollingStats(std::size_t window_size = 50)
  : window_size_(window_size) {}

  void push(double val)
  {
    if (!std::isfinite(val)) {
      return;
    }
    if (values_.size() >= window_size_) {
      values_.pop_front();
    }
    values_.push_back(val);
  }

  double mean() const
  {
    if (values_.empty()) {
      return 0.0;
    }
    const double sum = std::accumulate(values_.begin(), values_.end(), 0.0);
    return sum / static_cast<double>(values_.size());
  }

  double stddev() const
  {
    if (values_.size() < 2) {
      return 0.0;
    }
    const double m = mean();
    double sq_sum = 0.0;
    for (double v : values_) {
      const double d = v - m;
      sq_sum += d * d;
    }
    return std::sqrt(sq_sum / static_cast<double>(values_.size() - 1));
  }

  std::size_t count() const { return values_.size(); }

private:
  std::size_t window_size_;
  std::deque<double> values_;
};

inline ScanStats analyze_scan(
  const std::vector<float> & ranges,
  float range_min,
  float range_max)
{
  ScanStats stats;
  stats.total_beams = ranges.size();
  double sum = 0.0;
  double min_r = static_cast<double>(range_max);

  for (float r : ranges) {
    if (std::isfinite(r) && r >= range_min && r <= range_max) {
      ++stats.valid_beams;
      sum += static_cast<double>(r);
      if (static_cast<double>(r) < min_r) {
        min_r = static_cast<double>(r);
      }
    } else {
      ++stats.invalid_beams;
    }
  }

  stats.min_range = (stats.valid_beams > 0) ? min_r : 0.0;
  stats.mean_range = (stats.valid_beams > 0) ? (sum / static_cast<double>(stats.valid_beams)) : 0.0;
  stats.valid_ratio = (stats.total_beams > 0)
    ? static_cast<double>(stats.valid_beams) / static_cast<double>(stats.total_beams)
    : 0.0;
  return stats;
}

inline bool is_valid_quaternion(double x, double y, double z, double w, double tol = 0.05)
{
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || !std::isfinite(w)) {
    return false;
  }
  const double norm = std::sqrt(x * x + y * y + z * z + w * w);
  return std::abs(norm - 1.0) <= tol;
}

}  // namespace ominav_sensors
