#include "ominav_sensors/sensor_validator.hpp"
#include <gtest/gtest.h>
#include <limits>

TEST(SensorValidatorTest, AnalyzeScanHandlesValidAndInvalidBeams)
{
  std::vector<float> ranges = {
    1.0f, 2.0f, std::numeric_limits<float>::infinity(),
    std::numeric_limits<float>::quiet_NaN(), 0.05f, 15.0f, 3.0f
  };
  auto stats = ominav_sensors::analyze_scan(ranges, 0.12f, 12.0f);
  EXPECT_EQ(stats.total_beams, 7u);
  EXPECT_EQ(stats.valid_beams, 3u);
  EXPECT_EQ(stats.invalid_beams, 4u);
  EXPECT_NEAR(stats.min_range, 1.0, 1e-5);
  EXPECT_NEAR(stats.mean_range, 2.0, 1e-5);
}

TEST(SensorValidatorTest, QuaternionValidationDetectsBadNormAndNaN)
{
  EXPECT_TRUE(ominav_sensors::is_valid_quaternion(0.0, 0.0, 0.0, 1.0));
  EXPECT_FALSE(ominav_sensors::is_valid_quaternion(0.0, 0.0, 0.0, 2.0));
  EXPECT_FALSE(ominav_sensors::is_valid_quaternion(
    std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0, 1.0));
}

TEST(SensorValidatorTest, RollingStatsComputesMeanAndStddev)
{
  ominav_sensors::RollingStats rs(5);
  rs.push(1.0);
  rs.push(2.0);
  rs.push(3.0);
  EXPECT_NEAR(rs.mean(), 2.0, 1e-6);
  EXPECT_NEAR(rs.stddev(), 1.0, 1e-6);
}
