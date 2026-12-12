#include "ominav_obstacle_detection/obstacle_analyzer.hpp"
#include <gtest/gtest.h>
#include <vector>

TEST(ObstacleAnalyzerTest, DetectsStopSlowdownAndClearZones)
{
  std::vector<float> ranges(10, 5.0f);
  double min_dist = 0.0;
  std::vector<ominav_obstacle_detection::ObstacleCluster> clusters;

  auto s_clear = ominav_obstacle_detection::classify_corridor(
    ranges, -0.5f, 0.1f, 0.12f, 12.0f, 0.6, 0.5, 1.2, min_dist, clusters);
  EXPECT_EQ(s_clear, ominav_obstacle_detection::SafetyState::CLEAR);

  ranges[5] = 0.9f;
  auto s_slow = ominav_obstacle_detection::classify_corridor(
    ranges, -0.5f, 0.1f, 0.12f, 12.0f, 0.6, 0.5, 1.2, min_dist, clusters);
  EXPECT_EQ(s_slow, ominav_obstacle_detection::SafetyState::SLOWDOWN);

  ranges[5] = 0.35f;
  auto s_stop = ominav_obstacle_detection::classify_corridor(
    ranges, -0.5f, 0.1f, 0.12f, 12.0f, 0.6, 0.5, 1.2, min_dist, clusters);
  EXPECT_EQ(s_stop, ominav_obstacle_detection::SafetyState::STOP);
}
