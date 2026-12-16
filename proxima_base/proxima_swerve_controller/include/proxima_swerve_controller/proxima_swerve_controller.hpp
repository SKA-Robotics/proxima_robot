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
// Based on swerve_drive_controller.hpp from the swerve_drive_controller package
// (https://github.com/nitin2606/ros2_controllers, branch feature/swerve-drive-controller).
// Modified for the Proxima swerve base: steering limits, steering homing after activation,
// wheel speed projected onto the measured wheel direction, robot velocity ramp, steering speed
// limit, robot braking while the steering is far from its target.

#ifndef PROXIMA_SWERVE_CONTROLLER__PROXIMA_SWERVE_CONTROLLER_HPP_
#define PROXIMA_SWERVE_CONTROLLER__PROXIMA_SWERVE_CONTROLLER_HPP_

#include <array>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "controller_interface/chainable_controller_interface.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "proxima_swerve_controller/proxima_swerve_controller_parameters.hpp"
#include "proxima_swerve_controller/swerve_drive_kinematics.hpp"
#include "proxima_swerve_controller/twist_limiter.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "realtime_tools/realtime_thread_safe_box.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

namespace proxima_swerve_controller
{

using CallbackReturn = controller_interface::CallbackReturn;

/**
 * @brief One corner of the robot: a drive wheel and the steering joint that turns it.
 */
class SwerveModule
{
public:
  SwerveModule(
    hardware_interface::LoanedCommandInterface & wheel_velocity_command,
    const hardware_interface::LoanedStateInterface & wheel_velocity_state,
    hardware_interface::LoanedCommandInterface & steering_position_command,
    const hardware_interface::LoanedStateInterface & steering_position_state);

  /**
   * @brief Send a new command to the module.
   * @param wheel_velocity Wheel angular velocity (rad/s).
   * @param steering_angle Steering angle (rad).
   * @return false if any of the two commands could not be written.
   */
  [[nodiscard]] bool set_command(double wheel_velocity, double steering_angle);

  /// @brief Measured wheel angular velocity (rad/s), NaN if it could not be read.
  double get_wheel_velocity() const;

  /// @brief Measured steering angle (rad), NaN if it could not be read.
  double get_steering_angle() const;

private:
  std::reference_wrapper<hardware_interface::LoanedCommandInterface> wheel_velocity_command_;
  std::reference_wrapper<const hardware_interface::LoanedStateInterface> wheel_velocity_state_;
  std::reference_wrapper<hardware_interface::LoanedCommandInterface> steering_position_command_;
  std::reference_wrapper<const hardware_interface::LoanedStateInterface> steering_position_state_;
};

class ProximaSwerveController : public controller_interface::ChainableControllerInterface
{
  using TwistStamped = geometry_msgs::msg::TwistStamped;

public:
  ProximaSwerveController();

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;

  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::return_type update_reference_from_subscribers(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  controller_interface::return_type update_and_write_commands(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  CallbackReturn on_init() override;

  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;

  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;

  CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) override;

protected:
  /// After activation the steering first moves to 0 (homing), then the controller drives.
  enum class Mode { kHoming, kDriving };

  bool on_set_chained_mode(bool chained_mode) override;

  std::vector<hardware_interface::CommandInterface::SharedPtr> on_export_reference_interfaces_list()
    override;

  void reset();
  void halt();

  /// One homing step: move the steering targets towards 0, switch to kDriving when done.
  void update_homing(
    const rclcpp::Duration & period, const std::array<double, 4> & measured_steering_angles);

  // Order of all per-module arrays: front_left, front_right, rear_left, rear_right
  static constexpr std::size_t NUM_MODULES = 4;
  std::vector<std::string> wheel_joint_names_;
  std::vector<std::string> steering_joint_names_;
  std::array<double, NUM_MODULES> max_wheel_speeds_{};  // m/s
  SteeringLimits steering_limits_{};

  // Filled on activate, emptied on deactivate
  std::vector<SwerveModule> modules_;

  // Last commanded steering angles. During homing these are the ramp towards 0.
  std::array<double, NUM_MODULES> previous_steering_angles_{};

  Mode mode_ = Mode::kHoming;
  double homing_elapsed_seconds_ = 0.0;

  // Ramp of the robot velocity command (linear.* / angular.* parameters), reset on activate
  TwistLimiter twist_limiter_;
  // Braking or waiting for the steering: starts above steering_alignment_tolerance, ends within
  // steering_resume_tolerance
  bool wheels_wait_ = false;
  double steering_resume_tolerance_ = std::numeric_limits<double>::quiet_NaN();
  double steering_wait_seconds_ = 0.0;

  std::shared_ptr<ParamListener> param_listener_;
  Params params_;

  SwerveDriveKinematics swerve_drive_kinematics_;
  OdometryState odometry_{};

  rclcpp::Duration cmd_vel_timeout_ = rclcpp::Duration::from_seconds(0.5);
  rclcpp::Time previous_update_timestamp_{0, 0, RCL_CLOCK_UNINITIALIZED};
  // Set on activate: the first update starts the odometry time step again, so the time the
  // controller was inactive is not integrated.
  bool restart_odometry_time_ = true;

  rclcpp::Subscription<TwistStamped>::SharedPtr velocity_command_subscriber_ = nullptr;
  realtime_tools::RealtimeThreadSafeBox<TwistStamped> received_velocity_msg_;
  TwistStamped command_msg_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_publisher_ = nullptr;
  std::unique_ptr<realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>>
    realtime_odometry_publisher_ = nullptr;
  nav_msgs::msg::Odometry odometry_message_;

  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr odometry_transform_publisher_ = nullptr;
  std::unique_ptr<realtime_tools::RealtimePublisher<tf2_msgs::msg::TFMessage>>
    realtime_odometry_transform_publisher_ = nullptr;
  tf2_msgs::msg::TFMessage odometry_transform_message_;
};

}  // namespace proxima_swerve_controller

#endif  // PROXIMA_SWERVE_CONTROLLER__PROXIMA_SWERVE_CONTROLLER_HPP_
