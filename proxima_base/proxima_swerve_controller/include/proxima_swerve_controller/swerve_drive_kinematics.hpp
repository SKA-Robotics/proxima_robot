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
// Based on swerve_drive_kinematics.hpp from the swerve_drive_controller package
// (https://github.com/nitin2606/ros2_controllers, branch feature/swerve-drive-controller).
// Modified for the Proxima swerve base: optimize_wheel_commands() is replaced by
// limit_wheel_commands(), which keeps the steering inside its limits and projects the wheel
// speed onto the measured wheel direction.

#ifndef PROXIMA_SWERVE_CONTROLLER__SWERVE_DRIVE_KINEMATICS_HPP_
#define PROXIMA_SWERVE_CONTROLLER__SWERVE_DRIVE_KINEMATICS_HPP_

#include <array>
#include <cstddef>
#include <utility>

namespace proxima_swerve_controller
{

/**
 * @brief Struct to represent the kinematics command for a single wheel.
 */
struct WheelCommand
{
  double steering_angle;          // Steering angle in radians
  double drive_velocity;          // Drive velocity in meters per second (m/s)
  double drive_angular_velocity;  // Drive angular velocity in radians per second (rad/s)
  // Set by limit_wheel_command(): how far (rad) the measured steering angle still is from
  // steering_angle. 0 for a stopped wheel.
  double steering_error = 0.0;
};

/**
 * @brief Struct to represent the odometry state of the robot.
 */
struct OdometryState
{
  double x;      // X position in meters
  double y;      // Y position in meters
  double theta;  // Orientation (yaw) in radians
  double vx;     // Linear velocity in the x direction (m/s)
  double vy;     // Linear velocity in the y direction (m/s)
  double wz;     // Angular velocity about the z-axis (rad/s)
};

/**
 * @brief Range the steering joints can reach. 0 rad is straight ahead.
 */
struct SteeringLimits
{
  double min_angle;       // rad
  double max_angle;       // rad
  double flip_tolerance;  // rad, hysteresis before the wheel turns 180 degrees
};

class SwerveDriveKinematics
{
public:
  /// @brief Default Constructor
  SwerveDriveKinematics();

  /**
   * @brief Sets necessary params required for kinematics calculation.
   * @param wheel_base Distance between front and rear axles (meters).
   * @param track_width Distance between left and right wheels (meters).
   * @param x_offset Optional global x offset of wheel positions.
   * @param y_offset Optional global y offset of wheel positions.
   * @attention order enforced as: front_left, front_right, rear_left, rear_right
   */
  void calculate_wheel_position(
    double wheel_base, double track_width, double x_offset = 0.0, double y_offset = 0.0);

  /**
   * @brief Compute the wheel commands based on robot velocity commands.
   * @param linear_velocity_x Linear velocity in the x direction (m/s).
   * @param linear_velocity_y Linear velocity in the y direction (m/s).
   * @param angular_velocity_z Angular velocity about the z-axis (rad/s).
   * @param wheel_radius Radius of the wheel (meters). Same radius used for all wheels.
   * @return Array of wheel commands. The steering angle is the direction the wheel should move
   *         in, in (-pi, pi], and the velocities are not negative. limit_wheel_commands() turns
   *         them into commands the steering joints can reach.
   */
  std::array<WheelCommand, 4> compute_wheel_commands(
    double linear_velocity_x, double linear_velocity_y, double angular_velocity_z,
    double wheel_radius);

  /**
   * @brief Make the wheel commands reachable for steering joints with a limited range.
   *
   * A wheel at angle a driving forward moves the robot like the same wheel at a + pi driving
   * backward. With a range of 180 degrees, one of these is always inside the limits.
   * Per wheel:
   * - slower than min_wheel_speed: keep the previous steering angle, stop the wheel,
   * - otherwise pick the angle out of {a, a - pi, a + pi} inside the limits widened by
   *   flip_tolerance that is closest to the measured angle (straight-line distance, the joint
   *   cannot pass its limits), and clamp it to the limits,
   * - wheel speed = speed * cos(measured angle - a): the part of the wanted velocity the wheel
   *   gives in the direction it points now. The sign follows by itself, and a wheel that is still
   *   turning never pushes the robot the wrong way,
   * - steering_error = |measured angle - steering angle|, 0 for a stopped wheel (without a
   *   measurement the previous angle counts as measured).
   *
   * @param wheel_commands Output of compute_wheel_commands().
   * @param current_steering_angles Measured steering angles (rad).
   * @param previous_steering_angles Last commanded steering angles (rad).
   * @param limits Steering range and flip tolerance.
   * @param min_wheel_speed Wheel speed (m/s) below which the wheel stops and keeps its angle.
   * @return Steering angles inside the limits and signed wheel velocities.
   */
  static std::array<WheelCommand, 4> limit_wheel_commands(
    const std::array<WheelCommand, 4> & wheel_commands,
    const std::array<double, 4> & current_steering_angles,
    const std::array<double, 4> & previous_steering_angles, const SteeringLimits & limits,
    double min_wheel_speed);

  /// @brief limit_wheel_commands() for one wheel.
  static WheelCommand limit_wheel_command(
    const WheelCommand & wheel_command, double current_steering_angle,
    double previous_steering_angle, const SteeringLimits & limits, double min_wheel_speed);

  /**
   * @brief Update the odometry based on wheel velocities and elapsed time.
   * @param wheel_velocities Array of measured wheel velocities (m/s), signed.
   * @param steering_angles Array of measured steering angles (radians).
   * @param dt Time step (seconds).
   * @return Updated odometry state.
   */
  OdometryState update_odometry(
    const std::array<double, 4> & wheel_velocities, const std::array<double, 4> & steering_angles,
    double dt);

private:
  std::array<std::pair<double, double>, 4> wheel_positions_;  // Wheel Positions
  double sum_of_squared_wheel_distances_ = 1.0;  // Used to get the robot's turning speed
  OdometryState odometry_;                       // Current Odometry of the robot
};

}  // namespace proxima_swerve_controller

#endif  // PROXIMA_SWERVE_CONTROLLER__SWERVE_DRIVE_KINEMATICS_HPP_
