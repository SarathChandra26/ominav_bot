#pragma once

#include <algorithm>
#include <cmath>
#include <utility>

namespace ominav_control
{

struct WheelVelocities
{
  double left_rad_s{0.0};
  double right_rad_s{0.0};
};

struct Twist2D
{
  double linear_x{0.0};
  double angular_z{0.0};
};

struct ControlLimits
{
  double max_linear_vel{0.60};
  double max_angular_vel{1.50};
  double max_linear_accel{1.20};
  double max_angular_accel{2.50};
};

class DiffDriveKinematics
{
public:
  DiffDriveKinematics(double wheel_radius, double wheel_separation, const ControlLimits & limits)
  : wheel_radius_(wheel_radius),
    wheel_separation_(wheel_separation),
    limits_(limits)
  {}

  /**
   * Inverse kinematics:
   *   v_l = v - (L / 2) * omega,  omega_l = v_l / R
   *   v_r = v + (L / 2) * omega,  omega_r = v_r / R
   */
  WheelVelocities inverse(double linear_x, double angular_z) const
  {
    const double v_left = linear_x - 0.5 * wheel_separation_ * angular_z;
    const double v_right = linear_x + 0.5 * wheel_separation_ * angular_z;
    return {v_left / wheel_radius_, v_right / wheel_radius_};
  }

  /**
   * Forward kinematics:
   *   v     = (R / 2) * (omega_r + omega_l)
   *   omega = (R / L) * (omega_r - omega_l)
   */
  Twist2D forward(double left_rad_s, double right_rad_s) const
  {
    const double v = 0.5 * wheel_radius_ * (right_rad_s + left_rad_s);
    const double omega = (wheel_radius_ / wheel_separation_) * (right_rad_s - left_rad_s);
    return {v, omega};
  }

  Twist2D apply_limits(const Twist2D & target, const Twist2D & current, double dt) const
  {
    const double clamped_v = std::clamp(target.linear_x, -limits_.max_linear_vel, limits_.max_linear_vel);
    const double clamped_w = std::clamp(target.angular_z, -limits_.max_angular_vel, limits_.max_angular_vel);

    if (dt <= 0.0) {
      return {clamped_v, clamped_w};
    }

    const double max_dv = limits_.max_linear_accel * dt;
    const double max_dw = limits_.max_angular_accel * dt;

    const double dv = std::clamp(clamped_v - current.linear_x, -max_dv, max_dv);
    const double dw = std::clamp(clamped_w - current.angular_z, -max_dw, max_dw);

    return {current.linear_x + dv, current.angular_z + dw};
  }

private:
  double wheel_radius_;
  double wheel_separation_;
  ControlLimits limits_;
};

}  // namespace ominav_control
