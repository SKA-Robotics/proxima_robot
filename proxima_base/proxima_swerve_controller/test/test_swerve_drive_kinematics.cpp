// Copyright 2025 ros2_control development team
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// Based on test_swerve_drive_kinematics.cpp from the swerve_drive_controller package
// (https://github.com/nitin2606/ros2_controllers, branch feature/swerve-drive-controller).
// Modified for the Proxima swerve base: tests for limit_wheel_commands() instead of
// optimize_wheel_commands().

#include <gmock/gmock.h>

#include <array>
#include <cmath>
#include <limits>

#include "proxima_swerve_controller/swerve_drive_kinematics.hpp"

using proxima_swerve_controller::OdometryState;
using proxima_swerve_controller::SteeringLimits;
using proxima_swerve_controller::SwerveDriveKinematics;
using proxima_swerve_controller::WheelCommand;

namespace
{
constexpr double PI = 3.14159265358979323846;
constexpr double WHEELBASE = 0.5;
constexpr double TRACKWIDTH = 0.4;
constexpr double WHEEL_RADIUS = 0.05;
constexpr double TOLERANCE = 1e-9;

// Steering from -90 to 90 degrees, 10 degrees of hysteresis before a flip
constexpr SteeringLimits LIMITS{-PI / 2.0, PI / 2.0, 10.0 * PI / 180.0};
constexpr double MIN_WHEEL_SPEED = 0.001;

double deg(double degrees) { return degrees * PI / 180.0; }

// What compute_wheel_commands() gives for a wheel that should move in this direction
WheelCommand target(double direction_degrees, double speed = 1.0)
{
  return {deg(direction_degrees), speed, speed / WHEEL_RADIUS};
}

WheelCommand limit(const WheelCommand & command, double current_degrees, double previous = 0.0)
{
  return SwerveDriveKinematics::limit_wheel_command(
    command, deg(current_degrees), previous, LIMITS, MIN_WHEEL_SPEED);
}
}  // namespace

class SwerveDriveKinematicsTest : public ::testing::Test
{
protected:
  void SetUp() override { kinematics_.calculate_wheel_position(WHEELBASE, TRACKWIDTH); }

  // Feed the wheel commands for one robot velocity into the odometry, steps times
  OdometryState drive(double vx, double vy, double wz, double dt, int steps)
  {
    const auto commands = kinematics_.compute_wheel_commands(vx, vy, wz, WHEEL_RADIUS);
    std::array<double, 4> wheel_speeds{};
    std::array<double, 4> steering_angles{};
    for (std::size_t i = 0; i < 4; i++) {
      wheel_speeds[i] = commands[i].drive_velocity;
      steering_angles[i] = commands[i].steering_angle;
    }

    OdometryState state{};
    for (int step = 0; step < steps; step++) {
      state = kinematics_.update_odometry(wheel_speeds, steering_angles, dt);
    }
    return state;
  }

  SwerveDriveKinematics kinematics_;
};

TEST_F(SwerveDriveKinematicsTest, forward_command_points_all_wheels_straight)
{
  const auto commands = kinematics_.compute_wheel_commands(1.0, 0.0, 0.0, WHEEL_RADIUS);

  for (const auto & command : commands) {
    EXPECT_NEAR(command.steering_angle, 0.0, TOLERANCE);
    EXPECT_NEAR(command.drive_velocity, 1.0, TOLERANCE);
    EXPECT_NEAR(command.drive_angular_velocity, 1.0 / WHEEL_RADIUS, TOLERANCE);
  }
}

TEST_F(SwerveDriveKinematicsTest, sideways_command_points_all_wheels_left)
{
  const auto commands = kinematics_.compute_wheel_commands(0.0, 0.5, 0.0, WHEEL_RADIUS);

  for (const auto & command : commands) {
    EXPECT_NEAR(command.steering_angle, PI / 2.0, TOLERANCE);
    EXPECT_NEAR(command.drive_velocity, 0.5, TOLERANCE);
  }
}

TEST_F(SwerveDriveKinematicsTest, diagonal_command_points_all_wheels_at_45_degrees)
{
  const auto commands = kinematics_.compute_wheel_commands(0.3, 0.3, 0.0, WHEEL_RADIUS);

  for (const auto & command : commands) {
    EXPECT_NEAR(command.steering_angle, PI / 4.0, TOLERANCE);
    EXPECT_NEAR(command.drive_velocity, std::hypot(0.3, 0.3), TOLERANCE);
  }
}

TEST_F(SwerveDriveKinematicsTest, turn_in_place_points_wheels_around_the_center)
{
  const double wz = 1.0;
  const auto commands = kinematics_.compute_wheel_commands(0.0, 0.0, wz, WHEEL_RADIUS);

  // Order: front_left, front_right, rear_left, rear_right
  const std::array<double, 4> wheel_x = {
    {WHEELBASE / 2, WHEELBASE / 2, -WHEELBASE / 2, -WHEELBASE / 2}};
  const std::array<double, 4> wheel_y = {
    {TRACKWIDTH / 2, -TRACKWIDTH / 2, TRACKWIDTH / 2, -TRACKWIDTH / 2}};
  const double distance_to_center = std::hypot(WHEELBASE / 2, TRACKWIDTH / 2);

  for (std::size_t i = 0; i < 4; i++) {
    // Every wheel moves at the same speed on a circle around the robot center
    EXPECT_NEAR(commands[i].drive_velocity, wz * distance_to_center, TOLERANCE);

    // so it points at a right angle to the line from the center to the wheel
    const double wheel_direction_x = std::cos(commands[i].steering_angle);
    const double wheel_direction_y = std::sin(commands[i].steering_angle);
    const double dot_product = wheel_direction_x * wheel_x[i] + wheel_direction_y * wheel_y[i];
    EXPECT_NEAR(dot_product, 0.0, TOLERANCE);
  }
}

TEST(LimitWheelCommandTest, forward_keeps_steering_straight)
{
  const auto command = limit(target(0.0), 0.0);

  EXPECT_NEAR(command.steering_angle, 0.0, TOLERANCE);
  EXPECT_NEAR(command.drive_velocity, 1.0, TOLERANCE);
  EXPECT_NEAR(command.drive_angular_velocity, 1.0 / WHEEL_RADIUS, TOLERANCE);
}

TEST(LimitWheelCommandTest, backward_drives_wheel_backward_instead_of_turning)
{
  const auto command = limit(target(180.0), 0.0);

  EXPECT_NEAR(command.steering_angle, 0.0, TOLERANCE);
  EXPECT_NEAR(command.drive_velocity, -1.0, TOLERANCE);
  EXPECT_NEAR(command.drive_angular_velocity, -1.0 / WHEEL_RADIUS, TOLERANCE);
}

TEST(LimitWheelCommandTest, sideways_noise_keeps_steering_at_the_limit)
{
  // Driving sideways with a bit of backward noise: 92.9 degrees is past the 90 degree limit but
  // inside the flip tolerance, so the wheel stays at 90 degrees instead of turning to -87.1
  const auto command = limit(target(92.9), 88.0);

  EXPECT_NEAR(command.steering_angle, PI / 2.0, TOLERANCE);
  EXPECT_NEAR(command.drive_velocity, std::cos(deg(88.0 - 92.9)), TOLERANCE);
  EXPECT_GT(command.drive_velocity, 0.99);
}

TEST(LimitWheelCommandTest, sideways_noise_with_wheel_on_the_other_side_does_not_flip)
{
  const auto command = limit(target(92.9), -88.0);

  EXPECT_NEAR(command.steering_angle, deg(-87.1), TOLERANCE);
  EXPECT_NEAR(command.drive_velocity, std::cos(deg(-88.0 - 92.9)), TOLERANCE);
  EXPECT_LT(command.drive_velocity, -0.99);
}

TEST(LimitWheelCommandTest, direction_past_the_tolerance_flips_the_wheel)
{
  // 105 degrees is 15 degrees past the limit: the wheel turns over to -75 degrees
  const auto start = limit(target(105.0), 90.0);
  EXPECT_NEAR(start.steering_angle, deg(-75.0), TOLERANCE);
  // While it still points at 90 degrees, driving forward still helps
  EXPECT_NEAR(start.drive_velocity, std::cos(deg(90.0 - 105.0)), TOLERANCE);
  EXPECT_GT(start.drive_velocity, 0.0);

  // Halfway through the turn it already drives backward, slowly
  const auto halfway = limit(target(105.0), 0.0);
  EXPECT_NEAR(halfway.steering_angle, deg(-75.0), TOLERANCE);
  EXPECT_NEAR(halfway.drive_velocity, std::cos(deg(-105.0)), TOLERANCE);
  EXPECT_LT(halfway.drive_velocity, 0.0);

  // At the end of the turn it drives backward at full speed
  const auto done = limit(target(105.0), -75.0);
  EXPECT_NEAR(done.steering_angle, deg(-75.0), TOLERANCE);
  EXPECT_NEAR(done.drive_velocity, -1.0, TOLERANCE);
}

TEST(LimitWheelCommandTest, stop_keeps_the_previous_steering_angle)
{
  const auto stopped = limit(target(0.0, 0.0), 20.0, 0.3);
  EXPECT_NEAR(stopped.steering_angle, 0.3, TOLERANCE);
  EXPECT_NEAR(stopped.drive_velocity, 0.0, TOLERANCE);
  EXPECT_NEAR(stopped.drive_angular_velocity, 0.0, TOLERANCE);

  // Slower than min_wheel_speed counts as a stop too
  const auto too_slow = limit(target(70.0, MIN_WHEEL_SPEED / 2.0), 20.0, 0.3);
  EXPECT_NEAR(too_slow.steering_angle, 0.3, TOLERANCE);
  EXPECT_NEAR(too_slow.drive_velocity, 0.0, TOLERANCE);
}

TEST(LimitWheelCommandTest, missing_measurement_uses_the_previous_angle)
{
  const double previous = deg(10.0);
  const auto command = SwerveDriveKinematics::limit_wheel_command(
    target(20.0), std::numeric_limits<double>::quiet_NaN(), previous, LIMITS, MIN_WHEEL_SPEED);

  EXPECT_NEAR(command.steering_angle, deg(20.0), TOLERANCE);
  EXPECT_NEAR(command.drive_velocity, std::cos(deg(10.0 - 20.0)), TOLERANCE);
}

TEST(LimitWheelCommandTest, narrow_range_takes_the_closest_reachable_angle)
{
  // Only -60..60 degrees: 90 degrees cannot be reached, the closest side is taken
  const SteeringLimits narrow{deg(-60.0), deg(60.0), deg(10.0)};
  const auto command =
    SwerveDriveKinematics::limit_wheel_command(target(90.0), deg(50.0), 0.0, narrow, 0.0);

  EXPECT_NEAR(command.steering_angle, deg(60.0), TOLERANCE);
  EXPECT_GT(command.drive_velocity, 0.0);
}

TEST(LimitWheelCommandTest, steering_never_leaves_the_limits)
{
  for (double direction = -180.0; direction <= 180.0; direction += 1.0) {
    for (double current = -90.0; current <= 90.0; current += 15.0) {
      const auto command = limit(target(direction), current);

      EXPECT_GE(command.steering_angle, LIMITS.min_angle - TOLERANCE);
      EXPECT_LE(command.steering_angle, LIMITS.max_angle + TOLERANCE);

      // The wheel points along the wanted direction (forward or backward), up to the tolerance
      const double misalignment = std::remainder(command.steering_angle - deg(direction), PI);
      EXPECT_LE(std::abs(misalignment), LIMITS.flip_tolerance + TOLERANCE)
        << "direction " << direction << " current " << current;

      // The wheel speed is the projection onto the current wheel direction
      EXPECT_NEAR(command.drive_velocity, std::cos(deg(current - direction)), TOLERANCE);
    }
  }
}

TEST(LimitWheelCommandTest, array_version_handles_every_wheel)
{
  const std::array<WheelCommand, 4> targets = {
    {target(0.0), target(180.0), target(92.9), target(0.0, 0.0)}};
  const std::array<double, 4> current = {{0.0, 0.0, deg(88.0), 0.0}};
  const std::array<double, 4> previous = {{0.0, 0.0, 0.0, 0.4}};

  const auto commands = SwerveDriveKinematics::limit_wheel_commands(
    targets, current, previous, LIMITS, MIN_WHEEL_SPEED);

  EXPECT_NEAR(commands[0].drive_velocity, 1.0, TOLERANCE);
  EXPECT_NEAR(commands[1].drive_velocity, -1.0, TOLERANCE);
  EXPECT_NEAR(commands[2].steering_angle, PI / 2.0, TOLERANCE);
  EXPECT_NEAR(commands[3].steering_angle, 0.4, TOLERANCE);
  EXPECT_NEAR(commands[3].drive_velocity, 0.0, TOLERANCE);
}

TEST(LimitWheelCommandTest, steering_error_is_the_distance_from_the_measured_angle)
{
  EXPECT_NEAR(limit(target(30.0), 10.0).steering_error, deg(20.0), TOLERANCE);
  EXPECT_NEAR(limit(target(-30.0), 10.0).steering_error, deg(40.0), TOLERANCE);
  EXPECT_NEAR(limit(target(10.0), 10.0).steering_error, 0.0, TOLERANCE);

  // A flip: the wheel has the whole way from 90 to -75 degrees ahead of it
  EXPECT_NEAR(limit(target(105.0), 90.0).steering_error, deg(165.0), TOLERANCE);
}

TEST(LimitWheelCommandTest, steering_error_is_measured_to_the_angle_inside_the_limits)
{
  // 92.9 degrees is outside the limits, the wheel is sent to 90: only 2 degrees to go, so the
  // wheels do not wait for an angle the steering never gets to
  EXPECT_NEAR(limit(target(92.9), 88.0).steering_error, deg(2.0), TOLERANCE);
}

TEST(LimitWheelCommandTest, stopped_wheel_has_no_steering_error)
{
  EXPECT_NEAR(limit(target(0.0, 0.0), 20.0, 0.3).steering_error, 0.0, TOLERANCE);
}

TEST(LimitWheelCommandTest, steering_error_without_measurement_uses_the_previous_angle)
{
  const auto command = SwerveDriveKinematics::limit_wheel_command(
    target(20.0), std::numeric_limits<double>::quiet_NaN(), deg(10.0), LIMITS, MIN_WHEEL_SPEED);

  EXPECT_NEAR(command.steering_error, deg(10.0), TOLERANCE);
}

TEST_F(SwerveDriveKinematicsTest, odometry_straight_line)
{
  // 1 m/s forward for 10 x 0.1 s
  const auto state = drive(1.0, 0.0, 0.0, 0.1, 10);

  EXPECT_NEAR(state.x, 1.0, TOLERANCE);
  EXPECT_NEAR(state.y, 0.0, TOLERANCE);
  EXPECT_NEAR(state.theta, 0.0, TOLERANCE);
  EXPECT_NEAR(state.vx, 1.0, TOLERANCE);
  EXPECT_NEAR(state.vy, 0.0, TOLERANCE);
  EXPECT_NEAR(state.wz, 0.0, TOLERANCE);
}

TEST_F(SwerveDriveKinematicsTest, odometry_sideways_line)
{
  // 0.5 m/s to the left for 20 x 0.1 s
  const auto state = drive(0.0, 0.5, 0.0, 0.1, 20);

  EXPECT_NEAR(state.x, 0.0, TOLERANCE);
  EXPECT_NEAR(state.y, 1.0, TOLERANCE);
  EXPECT_NEAR(state.theta, 0.0, TOLERANCE);
}

TEST_F(SwerveDriveKinematicsTest, odometry_is_the_same_for_flipped_wheels)
{
  // Driving backward with the wheels turned to 180 degrees, or at 0 degrees spinning backward
  const std::array<double, 4> turned_angles = {{PI, PI, PI, PI}};
  const std::array<double, 4> forward_speeds = {{1.0, 1.0, 1.0, 1.0}};
  const std::array<double, 4> straight_angles = {{0.0, 0.0, 0.0, 0.0}};
  const std::array<double, 4> backward_speeds = {{-1.0, -1.0, -1.0, -1.0}};

  SwerveDriveKinematics turned;
  turned.calculate_wheel_position(WHEELBASE, TRACKWIDTH);
  const auto turned_state = turned.update_odometry(forward_speeds, turned_angles, 1.0);
  const auto flipped_state = kinematics_.update_odometry(backward_speeds, straight_angles, 1.0);

  EXPECT_NEAR(turned_state.x, -1.0, TOLERANCE);
  EXPECT_NEAR(flipped_state.x, -1.0, TOLERANCE);
  EXPECT_NEAR(turned_state.y, flipped_state.y, TOLERANCE);
  EXPECT_NEAR(turned_state.theta, flipped_state.theta, TOLERANCE);
}

TEST_F(SwerveDriveKinematicsTest, odometry_turn_in_place)
{
  // 1 rad/s for 10 x 0.1 s
  const auto state = drive(0.0, 0.0, 1.0, 0.1, 10);

  EXPECT_NEAR(state.x, 0.0, TOLERANCE);
  EXPECT_NEAR(state.y, 0.0, TOLERANCE);
  EXPECT_NEAR(state.theta, 1.0, TOLERANCE);
  EXPECT_NEAR(state.wz, 1.0, TOLERANCE);
}

TEST_F(SwerveDriveKinematicsTest, odometry_half_circle)
{
  // 1 m/s forward while turning left at 1 rad/s drives a circle with 1 m radius around (0, 1).
  // After pi seconds the robot is on the other side of the circle, facing backward.
  const int steps = 1000;
  const auto state = drive(1.0, 0.0, 1.0, PI / steps, steps);

  EXPECT_NEAR(state.x, 0.0, 1e-6);
  EXPECT_NEAR(state.y, 2.0, 1e-6);
  EXPECT_NEAR(state.theta, PI, 1e-6);
}

TEST_F(SwerveDriveKinematicsTest, odometry_heading_is_not_wrapped)
{
  // A full turn and a bit more: heading keeps counting up like in the other drive controllers
  const auto state = drive(0.0, 0.0, 1.0, 0.1, 70);

  EXPECT_NEAR(state.theta, 7.0, TOLERANCE);
}

TEST_F(SwerveDriveKinematicsTest, odometry_ignores_zero_time_step)
{
  drive(1.0, 0.0, 0.0, 0.1, 10);
  const auto state = drive(1.0, 0.0, 0.0, 0.0, 5);

  EXPECT_NEAR(state.x, 1.0, TOLERANCE);
  EXPECT_NEAR(state.y, 0.0, TOLERANCE);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleMock(&argc, argv);
  return RUN_ALL_TESTS();
}
