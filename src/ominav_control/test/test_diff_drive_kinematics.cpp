#include "ominav_control/diff_drive_kinematics.hpp"
#include <gtest/gtest.h>

TEST(DiffDriveKinematicsTest, InverseAndForwardRoundTrip)
{
  ominav_control::ControlLimits limits{0.6, 1.5, 1.2, 2.5};
  ominav_control::DiffDriveKinematics kin(0.08, 0.36, limits);

  const double v = 0.4;
  const double w = 0.5;
  auto wheels = kin.inverse(v, w);
  auto twist = kin.forward(wheels.left_rad_s, wheels.right_rad_s);

  EXPECT_NEAR(twist.linear_x, v, 1e-6);
  EXPECT_NEAR(twist.angular_z, w, 1e-6);
}

TEST(DiffDriveKinematicsTest, LimitsClampVelocityAndAcceleration)
{
  ominav_control::ControlLimits limits{0.6, 1.5, 1.0, 2.0};
  ominav_control::DiffDriveKinematics kin(0.08, 0.36, limits);

  auto out = kin.apply_limits({2.0, 5.0}, {0.0, 0.0}, 0.1);
  EXPECT_NEAR(out.linear_x, 0.1, 1e-6);
  EXPECT_NEAR(out.angular_z, 0.2, 1e-6);
}
