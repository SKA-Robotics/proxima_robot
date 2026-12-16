#include "proxima_swerve_controller/twist_limiter.hpp"

#include <algorithm>
#include <cmath>

namespace proxima_swerve_controller
{

namespace
{

/// Rate limit of one step: the deceleration while slowing down, if it is set.
double rate_limit(double acceleration, double deceleration, bool slowing_down)
{
  if (slowing_down && std::isfinite(deceleration)) {
    return deceleration;
  }
  return acceleration;
}

/// Part of a step of length `distance` that a rate of `max_rate` allows in `dt` (0 to 1).
double allowed_fraction(double distance, double max_rate, double dt)
{
  if (!std::isfinite(max_rate) || !(distance > 0.0)) {
    return 1.0;
  }
  return std::min(1.0, max_rate * dt / distance);
}

}  // namespace

TwistLimiter::TwistLimiter(const TwistLimits & limits) : limits_(limits) {}

void TwistLimiter::reset(const PlanarTwist & twist) { last_ = twist; }

PlanarTwist TwistLimiter::limit(const PlanarTwist & command, double dt)
{
  // Too fast: scale the whole command, so the direction and the curvature stay the same
  double scale = 1.0;
  const double linear_speed = std::hypot(command.linear_x, command.linear_y);
  if (std::isfinite(limits_.linear_max_velocity) && linear_speed > limits_.linear_max_velocity) {
    scale = std::min(scale, limits_.linear_max_velocity / linear_speed);
  }
  const double angular_speed = std::abs(command.angular_z);
  if (std::isfinite(limits_.angular_max_velocity) && angular_speed > limits_.angular_max_velocity) {
    scale = std::min(scale, limits_.angular_max_velocity / angular_speed);
  }
  const PlanarTwist target{
    command.linear_x * scale, command.linear_y * scale, command.angular_z * scale};

  const double dx = target.linear_x - last_.linear_x;
  const double dy = target.linear_y - last_.linear_y;
  const double dz = target.angular_z - last_.angular_z;

  // A step against the current velocity makes the speed smaller
  const bool linear_slowing_down = dx * last_.linear_x + dy * last_.linear_y < 0.0;
  const bool angular_slowing_down = dz * last_.angular_z < 0.0;

  const double step_time = std::max(dt, 0.0);
  const double fraction = std::min(
    allowed_fraction(
      std::hypot(dx, dy),
      rate_limit(
        limits_.linear_max_acceleration, limits_.linear_max_deceleration, linear_slowing_down),
      step_time),
    allowed_fraction(
      std::abs(dz),
      rate_limit(
        limits_.angular_max_acceleration, limits_.angular_max_deceleration, angular_slowing_down),
      step_time));

  // The same fraction for every axis: the output moves straight towards the command
  last_ = {
    last_.linear_x + fraction * dx, last_.linear_y + fraction * dy,
    last_.angular_z + fraction * dz};
  return last_;
}

}  // namespace proxima_swerve_controller
