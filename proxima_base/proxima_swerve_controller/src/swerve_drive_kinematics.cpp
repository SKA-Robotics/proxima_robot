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
// Based on swerve_drive_kinematics.cpp from the swerve_drive_controller package
// (https://github.com/nitin2606/ros2_controllers, branch feature/swerve-drive-controller).
// Modified for the Proxima swerve base: optimize_wheel_commands() is replaced by
// limit_wheel_commands().

#include "proxima_swerve_controller/swerve_drive_kinematics.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace proxima_swerve_controller
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
}  // namespace

SwerveDriveKinematics::SwerveDriveKinematics() : odometry_{0.0, 0.0, 0.0, 0.0, 0.0, 0.0} {}

void SwerveDriveKinematics::calculate_wheel_position(
  double wheel_base, double track_width, double x_offset, double y_offset)
{
  double half_length = wheel_base / 2.0;
  double half_width = track_width / 2.0;

  wheel_positions_[0] = {half_length - x_offset, half_width - y_offset};    // Front Left  (+x, +y)
  wheel_positions_[1] = {half_length - x_offset, -half_width - y_offset};   // Front Right (+x, -y)
  wheel_positions_[2] = {-half_length - x_offset, half_width - y_offset};   // Rear Left   (-x, +y)
  wheel_positions_[3] = {-half_length - x_offset, -half_width - y_offset};  // Rear Right  (-x, -y)

  sum_of_squared_wheel_distances_ = 0.0;
  for (const auto & [wx, wy] : wheel_positions_) {
    sum_of_squared_wheel_distances_ += wx * wx + wy * wy;
  }
}

std::array<WheelCommand, 4> SwerveDriveKinematics::compute_wheel_commands(
  double linear_velocity_x, double linear_velocity_y, double angular_velocity_z,
  double wheel_radius)
{
  std::array<WheelCommand, 4> wheel_commands;

  for (std::size_t i = 0; i < 4; i++) {
    const auto & [wx, wy] = wheel_positions_[i];

    double vx = linear_velocity_x - angular_velocity_z * wy;
    double vy = linear_velocity_y + angular_velocity_z * wx;

    double linear_speed = std::hypot(vx, vy);
    double steering = std::atan2(vy, vx);

    wheel_commands[i].drive_velocity = linear_speed;

    wheel_commands[i].drive_angular_velocity = linear_speed / wheel_radius;  // rad/s

    wheel_commands[i].steering_angle = steering;
  }

  return wheel_commands;
}

std::array<WheelCommand, 4> SwerveDriveKinematics::limit_wheel_commands(
  const std::array<WheelCommand, 4> & wheel_commands,
  const std::array<double, 4> & current_steering_angles,
  const std::array<double, 4> & previous_steering_angles, const SteeringLimits & limits,
  double min_wheel_speed)
{
  std::array<WheelCommand, 4> limited_commands;
  for (std::size_t i = 0; i < 4; i++) {
    limited_commands[i] = limit_wheel_command(
      wheel_commands[i], current_steering_angles[i], previous_steering_angles[i], limits,
      min_wheel_speed);
  }
  return limited_commands;
}

WheelCommand SwerveDriveKinematics::limit_wheel_command(
  const WheelCommand & wheel_command, double current_steering_angle, double previous_steering_angle,
  const SteeringLimits & limits, double min_wheel_speed)
{
  // Stop, or a speed so small that its direction is just noise: keep the steering where it is.
  // A NaN speed also ends up here.
  if (!(wheel_command.drive_velocity > min_wheel_speed)) {
    return {previous_steering_angle, 0.0, 0.0};
  }

  // Without a measurement, assume the steering reached its last target
  const double current_angle =
    std::isfinite(current_steering_angle) ? current_steering_angle : previous_steering_angle;

  const double direction = wheel_command.steering_angle;
  const double lowest = limits.min_angle - limits.flip_tolerance;
  const double highest = limits.max_angle + limits.flip_tolerance;

  // Same wheel motion: (direction, forward), (direction - pi, backward), (direction + pi, backward).
  // Take the one inside the widened limits that is closest to the current angle. The distance is a
  // plain difference: the joint cannot go through its limits, so there is no shorter way around.
  // If none is inside (limits narrower than 180 degrees), take the one closest to the limits.
  double best_angle = direction;
  double best_violation = std::numeric_limits<double>::infinity();
  double best_distance = std::numeric_limits<double>::infinity();
  for (const double candidate : {direction, direction - kPi, direction + kPi}) {
    const double violation = std::max({0.0, lowest - candidate, candidate - highest});
    const double distance = std::abs(candidate - current_angle);
    if (violation < best_violation || (violation == best_violation && distance < best_distance)) {
      best_angle = candidate;
      best_violation = violation;
      best_distance = distance;
    }
  }

  // The part of the wanted velocity the wheel gives in the direction it points now
  const double projection = std::cos(current_angle - direction);

  const double steering_angle = std::clamp(best_angle, limits.min_angle, limits.max_angle);
  return {
    steering_angle, wheel_command.drive_velocity * projection,
    wheel_command.drive_angular_velocity * projection, std::abs(current_angle - steering_angle)};
}

OdometryState SwerveDriveKinematics::update_odometry(
  const std::array<double, 4> & wheel_velocities, const std::array<double, 4> & steering_angles,
  double dt)
{
  // Compute robot-centric velocity (assuming perfect wheel control)
  double vx_sum = 0.0, vy_sum = 0.0, wz_sum = 0.0;
  for (std::size_t i = 0; i < 4; i++) {
    double vx = wheel_velocities[i] * std::cos(steering_angles[i]);
    double vy = wheel_velocities[i] * std::sin(steering_angles[i]);

    // Accumulate contributions to linear and angular velocities
    vx_sum += vx;
    vy_sum += vy;

    wz_sum += (vy * wheel_positions_[i].first - vx * wheel_positions_[i].second);
  }

  odometry_.vx = vx_sum / 4.0;
  odometry_.vy = vy_sum / 4.0;
  odometry_.wz = wz_sum / sum_of_squared_wheel_distances_;

  if (std::fabs(dt) < 1e-6) {
    return odometry_;
  }

  const double dx = odometry_.vx * dt;
  const double dy = odometry_.vy * dt;
  const double dtheta = odometry_.wz * dt;

  if (std::fabs(dtheta) < 1e-6) {
    // For very small heading changes, approximate to straight-line motion
    odometry_.x += dx * std::cos(odometry_.theta) - dy * std::sin(odometry_.theta);
    odometry_.y += dx * std::sin(odometry_.theta) + dy * std::cos(odometry_.theta);
    odometry_.theta += dtheta;
  } else {
    // Exact integration along the arc the robot drives while turning
    const double theta_old = odometry_.theta;
    odometry_.theta += dtheta;
    odometry_.x += (dx / dtheta) * (std::sin(odometry_.theta) - std::sin(theta_old)) +
                   (dy / dtheta) * (std::cos(odometry_.theta) - std::cos(theta_old));
    odometry_.y += -(dx / dtheta) * (std::cos(odometry_.theta) - std::cos(theta_old)) +
                   (dy / dtheta) * (std::sin(odometry_.theta) - std::sin(theta_old));
  }

  return odometry_;
}

}  // namespace proxima_swerve_controller
