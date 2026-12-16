// Tests of TwistLimiter: the robot velocity ramp with all axes limited together.

#include <gmock/gmock.h>

#include <cmath>

#include "proxima_swerve_controller/twist_limiter.hpp"

namespace proxima_swerve_controller
{

namespace
{
constexpr double TOLERANCE = 1e-9;
constexpr double DT = 0.01;  // 100 Hz, as in the controller config

void expect_twist(const PlanarTwist & twist, double linear_x, double linear_y, double angular_z)
{
  EXPECT_NEAR(twist.linear_x, linear_x, TOLERANCE);
  EXPECT_NEAR(twist.linear_y, linear_y, TOLERANCE);
  EXPECT_NEAR(twist.angular_z, angular_z, TOLERANCE);
}
}  // namespace

TEST(TwistLimiterTest, without_limits_the_command_passes_unchanged)
{
  TwistLimiter limiter;
  expect_twist(limiter.limit({1.0, -2.0, 3.0}, DT), 1.0, -2.0, 3.0);
  expect_twist(limiter.limit({0.0, 0.0, 0.0}, DT), 0.0, 0.0, 0.0);
}

TEST(TwistLimiterTest, too_fast_linear_command_is_scaled_as_a_whole)
{
  TwistLimits limits;
  limits.linear_max_velocity = 0.5;
  TwistLimiter limiter(limits);

  // (0.6, 0.8) is 1 m/s: everything is halved, also the turn, so the path keeps its shape
  expect_twist(limiter.limit({0.6, 0.8, 1.0}, DT), 0.3, 0.4, 0.5);
}

TEST(TwistLimiterTest, too_fast_turn_is_scaled_as_a_whole)
{
  TwistLimits limits;
  limits.angular_max_velocity = 1.0;
  TwistLimiter limiter(limits);

  expect_twist(limiter.limit({0.4, 0.0, -2.0}, DT), 0.2, 0.0, -1.0);
}

TEST(TwistLimiterTest, acceleration_ramps_up_the_speed)
{
  TwistLimits limits;
  limits.linear_max_acceleration = 0.5;
  TwistLimiter limiter(limits);

  // 0.5 m/s^2 * 0.01 s = 0.005 m/s per step
  expect_twist(limiter.limit({1.0, 0.0, 0.0}, DT), 0.005, 0.0, 0.0);
  expect_twist(limiter.limit({1.0, 0.0, 0.0}, DT), 0.010, 0.0, 0.0);

  // 1 m/s after 2 s, then it stays there
  for (int step = 0; step < 250; step++) {
    limiter.limit({1.0, 0.0, 0.0}, DT);
  }
  expect_twist(limiter.last(), 1.0, 0.0, 0.0);
}

TEST(TwistLimiterTest, linear_acceleration_limits_the_length_of_the_change)
{
  TwistLimits limits;
  limits.linear_max_acceleration = 0.5;
  TwistLimiter limiter(limits);

  // Diagonal: the step is 0.005 m/s long in total, not 0.005 m/s on each axis
  const auto twist = limiter.limit({1.0, 1.0, 0.0}, DT);
  EXPECT_NEAR(std::hypot(twist.linear_x, twist.linear_y), 0.005, TOLERANCE);
  EXPECT_NEAR(twist.linear_x, twist.linear_y, TOLERANCE);
}

TEST(TwistLimiterTest, ramp_keeps_the_ratio_of_the_axes)
{
  TwistLimits limits;
  limits.linear_max_acceleration = 0.5;
  limits.angular_max_acceleration = 2.0;
  TwistLimiter limiter(limits);

  // Alone, angular.z could ramp 4 times faster than linear.x. It follows linear.x instead, so the
  // turn radius stays the commanded 1 m during the whole ramp.
  for (int step = 0; step < 150; step++) {
    const auto twist = limiter.limit({0.5, 0.0, 0.5}, DT);
    EXPECT_NEAR(twist.angular_z, twist.linear_x, TOLERANCE);
  }
  expect_twist(limiter.last(), 0.5, 0.0, 0.5);
}

TEST(TwistLimiterTest, the_tighter_limit_sets_the_pace)
{
  TwistLimits limits;
  limits.linear_max_acceleration = 1.0;
  limits.angular_max_acceleration = 0.1;
  TwistLimiter limiter(limits);

  // angular.z may change by 0.001 rad/s, 0.1 % of the command, so linear.x gets 0.1 % too
  expect_twist(limiter.limit({1.0, 0.0, 1.0}, DT), 0.001, 0.0, 0.001);
}

TEST(TwistLimiterTest, deceleration_has_its_own_limit)
{
  TwistLimits limits;
  limits.linear_max_acceleration = 0.5;
  limits.linear_max_deceleration = 1.0;
  TwistLimiter limiter(limits);
  limiter.reset({0.5, 0.0, 0.0});

  // Slowing down: 1.0 m/s^2 * 0.01 s = 0.01 m/s per step
  expect_twist(limiter.limit({0.0, 0.0, 0.0}, DT), 0.49, 0.0, 0.0);
}

TEST(TwistLimiterTest, without_deceleration_limit_the_acceleration_limit_brakes)
{
  TwistLimits limits;
  limits.linear_max_acceleration = 0.5;
  TwistLimiter limiter(limits);
  limiter.reset({0.5, 0.0, 0.0});

  expect_twist(limiter.limit({0.0, 0.0, 0.0}, DT), 0.495, 0.0, 0.0);
}

TEST(TwistLimiterTest, reversing_brakes_first_then_accelerates)
{
  TwistLimits limits;
  limits.linear_max_acceleration = 0.5;
  limits.linear_max_deceleration = 1.0;
  TwistLimiter limiter(limits);
  limiter.reset({0.005, 0.0, 0.0});

  // Driving forward, command backward: the step brakes (deceleration, 0.01 m/s)
  expect_twist(limiter.limit({-1.0, 0.0, 0.0}, DT), -0.005, 0.0, 0.0);
  // Now driving backward and getting faster: acceleration (0.005 m/s)
  expect_twist(limiter.limit({-1.0, 0.0, 0.0}, DT), -0.010, 0.0, 0.0);
}

TEST(TwistLimiterTest, angular_deceleration_has_its_own_limit)
{
  TwistLimits limits;
  limits.angular_max_acceleration = 1.0;
  limits.angular_max_deceleration = 2.0;
  TwistLimiter limiter(limits);
  limiter.reset({0.0, 0.0, 1.0});

  expect_twist(limiter.limit({0.0, 0.0, 0.0}, DT), 0.0, 0.0, 0.98);
}

TEST(TwistLimiterTest, direction_change_goes_straight_between_the_commands)
{
  TwistLimits limits;
  limits.linear_max_acceleration = 0.5;
  TwistLimiter limiter(limits);
  limiter.reset({0.5, 0.0, 0.0});

  // From forward to left at the same speed. The output moves along the straight line between the
  // two commands (x + y = 0.5): it slows down to 0.35 m/s in the middle and turns smoothly.
  for (int step = 0; step < 200; step++) {
    const auto twist = limiter.limit({0.0, 0.5, 0.0}, DT);
    EXPECT_NEAR(twist.linear_x + twist.linear_y, 0.5, TOLERANCE);
  }
  expect_twist(limiter.last(), 0.0, 0.5, 0.0);
}

TEST(TwistLimiterTest, no_time_step_keeps_the_last_output)
{
  TwistLimits limits;
  limits.linear_max_acceleration = 0.5;
  TwistLimiter limiter(limits);

  expect_twist(limiter.limit({1.0, 0.0, 0.0}, DT), 0.005, 0.0, 0.0);
  expect_twist(limiter.limit({1.0, 0.0, 0.0}, 0.0), 0.005, 0.0, 0.0);
  expect_twist(limiter.limit({1.0, 0.0, 0.0}, -DT), 0.005, 0.0, 0.0);
}

TEST(TwistLimiterTest, reset_starts_from_the_given_twist)
{
  TwistLimits limits;
  limits.linear_max_acceleration = 0.5;
  TwistLimiter limiter(limits);

  limiter.limit({1.0, 0.0, 0.0}, DT);
  limiter.reset();
  expect_twist(limiter.last(), 0.0, 0.0, 0.0);

  limiter.reset({0.2, 0.1, 0.3});
  expect_twist(limiter.last(), 0.2, 0.1, 0.3);
}

}  // namespace proxima_swerve_controller
