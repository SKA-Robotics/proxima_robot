// Velocity, acceleration and deceleration limits for the robot velocity command of the Proxima
// swerve base. The parameters follow diff_drive_controller, but the three axes are limited
// together instead of one by one.

#ifndef PROXIMA_SWERVE_CONTROLLER__TWIST_LIMITER_HPP_
#define PROXIMA_SWERVE_CONTROLLER__TWIST_LIMITER_HPP_

#include <limits>

namespace proxima_swerve_controller
{

/// Robot velocity in the plane.
struct PlanarTwist
{
  double linear_x = 0.0;   // m/s
  double linear_y = 0.0;   // m/s
  double angular_z = 0.0;  // rad/s
};

/// Limits for TwistLimiter. NaN means no limit.
struct TwistLimits
{
  static constexpr double kNoLimit = std::numeric_limits<double>::quiet_NaN();

  double linear_max_velocity = kNoLimit;       // m/s, length of (linear_x, linear_y)
  double linear_max_acceleration = kNoLimit;   // m/s^2
  double linear_max_deceleration = kNoLimit;   // m/s^2, NaN: same as the acceleration
  double angular_max_velocity = kNoLimit;      // rad/s
  double angular_max_acceleration = kNoLimit;  // rad/s^2
  double angular_max_deceleration = kNoLimit;  // rad/s^2, NaN: same as the acceleration
};

/**
 * @brief Limits the robot velocity command, keeping its direction.
 *
 * Limiting linear_x, linear_y and angular_z one by one (like diff_drive_controller does) changes
 * their ratio while one axis is still ramping and another is already done. For a swerve robot that
 * means other wheel directions: the steering travels more and the robot leaves the commanded path.
 * Here the whole twist is limited together:
 * - a command faster than a velocity limit is scaled down as a whole,
 * - every step moves the output along the straight line from the last output to the command, as
 *   far as the tighter of the linear and the angular limit allows.
 * The ratio of the axes stays the commanded one, so while the robot speeds up or slows down along
 * one command, the wheel directions do not change at all.
 *
 * A step that makes the speed smaller (it points against the current velocity) is limited by the
 * deceleration, any other step by the acceleration. The linear limits apply to the length of the
 * (linear_x, linear_y) vector.
 */
class TwistLimiter
{
public:
  explicit TwistLimiter(const TwistLimits & limits = TwistLimits{});

  /// Start again from `twist`, by default from standstill.
  void reset(const PlanarTwist & twist = PlanarTwist{});

  /**
   * @brief Limit the next command.
   * @param command Wanted robot velocity, all values finite.
   * @param dt Time since the last call (s). With dt <= 0 an acceleration limit allows no change.
   * @return The limited velocity. It is also the start of the next step.
   */
  PlanarTwist limit(const PlanarTwist & command, double dt);

  /// The last output of limit() (or the twist given to reset()).
  const PlanarTwist & last() const { return last_; }

private:
  TwistLimits limits_;
  PlanarTwist last_;
};

}  // namespace proxima_swerve_controller

#endif  // PROXIMA_SWERVE_CONTROLLER__TWIST_LIMITER_HPP_
