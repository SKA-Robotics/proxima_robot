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
// Based on swerve_drive_controller.cpp from the swerve_drive_controller package
// (https://github.com/nitin2606/ros2_controllers, branch feature/swerve-drive-controller).
// Modified for the Proxima swerve base:
// - steering limits (SwerveDriveKinematics::limit_wheel_commands) instead of a free 360 degree
//   steering optimization,
// - wheel speed projected onto the measured wheel direction instead of a clamped cos() scale,
// - steering homing to 0 after activation, deactivation stops the wheels and keeps the steering,
// - NaN-safe state reads, cmd_vel_timeout default 0.5 s, odometry time step restarted on
//   activation,
// - robot velocity ramp (TwistLimiter, all axes together), steering speed limit, robot braking
//   (from standstill: wheels waiting) while the steering is far from its target.

#include "proxima_swerve_controller/proxima_swerve_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "controller_interface/helpers.hpp"
#include "controller_interface/tf_prefix.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/logging.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace
{

constexpr auto DEFAULT_COMMAND_TOPIC = "~/cmd_vel";
constexpr auto DEFAULT_ODOMETRY_TOPIC = "~/odom";
constexpr auto DEFAULT_TRANSFORM_TOPIC = "/tf";

// Size of one side of the 6x6 odometry covariance matrices
constexpr std::size_t NUM_DIMENSIONS = 6;

constexpr double kPi = 3.14159265358979323846;

// How often (ms) an unfinished homing is reported after its timeout
constexpr int HOMING_ERROR_LOG_PERIOD_MS = 2000;

// After this long (s) of wheels waiting for the steering, the wait is reported (every 2 s)
constexpr double STEERING_WAIT_WARNING_S = 2.0;
constexpr int STEERING_WAIT_LOG_PERIOD_MS = 2000;

const std::array<const char *, 4> MODULE_LABELS = {
  {"front_left", "front_right", "rear_left", "rear_right"}};

/// Move value towards target by at most max_step, ending exactly on target.
double move_towards(double value, double target, double max_step)
{
  if (value < target) {
    return std::min(value + max_step, target);
  }
  return std::max(value - max_step, target);
}

}  // namespace

namespace proxima_swerve_controller
{

using controller_interface::interface_configuration_type;
using controller_interface::InterfaceConfiguration;
using hardware_interface::HW_IF_POSITION;
using hardware_interface::HW_IF_VELOCITY;

SwerveModule::SwerveModule(
  hardware_interface::LoanedCommandInterface & wheel_velocity_command,
  const hardware_interface::LoanedStateInterface & wheel_velocity_state,
  hardware_interface::LoanedCommandInterface & steering_position_command,
  const hardware_interface::LoanedStateInterface & steering_position_state)
: wheel_velocity_command_(wheel_velocity_command),
  wheel_velocity_state_(wheel_velocity_state),
  steering_position_command_(steering_position_command),
  steering_position_state_(steering_position_state)
{
}

bool SwerveModule::set_command(double wheel_velocity, double steering_angle)
{
  const bool wheel_ok = wheel_velocity_command_.get().set_value(wheel_velocity);
  const bool steering_ok = steering_position_command_.get().set_value(steering_angle);
  return wheel_ok && steering_ok;
}

double SwerveModule::get_wheel_velocity() const
{
  return wheel_velocity_state_.get().get_optional().value_or(
    std::numeric_limits<double>::quiet_NaN());
}

double SwerveModule::get_steering_angle() const
{
  return steering_position_state_.get().get_optional().value_or(
    std::numeric_limits<double>::quiet_NaN());
}

ProximaSwerveController::ProximaSwerveController()
: controller_interface::ChainableControllerInterface()
{
}

CallbackReturn ProximaSwerveController::on_init()
{
  try {
    param_listener_ = std::make_shared<ParamListener>(get_node());
    params_ = param_listener_->get_params();

    swerve_drive_kinematics_.calculate_wheel_position(
      params_.wheelbase, params_.trackwidth, params_.offset[0], params_.offset[1]);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(
      get_node()->get_logger(), "Exception thrown during init stage with message: %s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

InterfaceConfiguration ProximaSwerveController::command_interface_configuration() const
{
  std::vector<std::string> conf_names;
  conf_names.push_back(params_.front_left_wheel_joint + "/" + HW_IF_VELOCITY);
  conf_names.push_back(params_.front_right_wheel_joint + "/" + HW_IF_VELOCITY);
  conf_names.push_back(params_.rear_left_wheel_joint + "/" + HW_IF_VELOCITY);
  conf_names.push_back(params_.rear_right_wheel_joint + "/" + HW_IF_VELOCITY);
  conf_names.push_back(params_.front_left_axle_joint + "/" + HW_IF_POSITION);
  conf_names.push_back(params_.front_right_axle_joint + "/" + HW_IF_POSITION);
  conf_names.push_back(params_.rear_left_axle_joint + "/" + HW_IF_POSITION);
  conf_names.push_back(params_.rear_right_axle_joint + "/" + HW_IF_POSITION);
  return {interface_configuration_type::INDIVIDUAL, conf_names};
}

InterfaceConfiguration ProximaSwerveController::state_interface_configuration() const
{
  std::vector<std::string> conf_names;
  conf_names.push_back(params_.front_left_wheel_joint + "/" + HW_IF_VELOCITY);
  conf_names.push_back(params_.front_right_wheel_joint + "/" + HW_IF_VELOCITY);
  conf_names.push_back(params_.rear_left_wheel_joint + "/" + HW_IF_VELOCITY);
  conf_names.push_back(params_.rear_right_wheel_joint + "/" + HW_IF_VELOCITY);
  conf_names.push_back(params_.front_left_axle_joint + "/" + HW_IF_POSITION);
  conf_names.push_back(params_.front_right_axle_joint + "/" + HW_IF_POSITION);
  conf_names.push_back(params_.rear_left_axle_joint + "/" + HW_IF_POSITION);
  conf_names.push_back(params_.rear_right_axle_joint + "/" + HW_IF_POSITION);
  return {interface_configuration_type::INDIVIDUAL, conf_names};
}

CallbackReturn ProximaSwerveController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  auto logger = get_node()->get_logger();
  try {
    wheel_joint_names_ = {
      params_.front_left_wheel_joint, params_.front_right_wheel_joint,
      params_.rear_left_wheel_joint, params_.rear_right_wheel_joint};
    steering_joint_names_ = {
      params_.front_left_axle_joint, params_.front_right_axle_joint, params_.rear_left_axle_joint,
      params_.rear_right_axle_joint};
    max_wheel_speeds_ = {
      {params_.front_left_velocity_threshold, params_.front_right_velocity_threshold,
       params_.rear_left_velocity_threshold, params_.rear_right_velocity_threshold}};

    for (std::size_t i = 0; i < NUM_MODULES; i++) {
      if (wheel_joint_names_[i].empty()) {
        RCLCPP_ERROR(logger, "%s_wheel_joint is not set", MODULE_LABELS[i]);
        return CallbackReturn::ERROR;
      }
      if (steering_joint_names_[i].empty()) {
        RCLCPP_ERROR(logger, "%s_axle_joint is not set", MODULE_LABELS[i]);
        return CallbackReturn::ERROR;
      }
    }

    steering_limits_ = {
      params_.steering_min_angle, params_.steering_max_angle, params_.steering_flip_tolerance};
    if (steering_limits_.max_angle - steering_limits_.min_angle < kPi - 1e-6) {
      RCLCPP_WARN(
        logger,
        "Steering range [%.3f, %.3f] rad is narrower than 180 degrees, so some driving directions "
        "can only be reached approximately.",
        steering_limits_.min_angle, steering_limits_.max_angle);
    }

    // A comparison with NaN (not set) is false
    if (params_.steering_resume_tolerance > params_.steering_alignment_tolerance) {
      RCLCPP_ERROR(
        logger,
        "steering_resume_tolerance (%.3f rad) must not be larger than "
        "steering_alignment_tolerance (%.3f rad)",
        params_.steering_resume_tolerance, params_.steering_alignment_tolerance);
      return CallbackReturn::ERROR;
    }
    steering_resume_tolerance_ = std::isfinite(params_.steering_resume_tolerance)
                                   ? params_.steering_resume_tolerance
                                   : params_.steering_alignment_tolerance;

    // Reserve here so that on_activate does not need to grow the vector
    modules_.reserve(NUM_MODULES);

    cmd_vel_timeout_ = rclcpp::Duration::from_seconds(params_.cmd_vel_timeout);

    TwistLimits twist_limits;
    twist_limits.linear_max_velocity = params_.linear.max_velocity;
    twist_limits.linear_max_acceleration = params_.linear.max_acceleration;
    twist_limits.linear_max_deceleration = params_.linear.max_deceleration;
    twist_limits.angular_max_velocity = params_.angular.max_velocity;
    twist_limits.angular_max_acceleration = params_.angular.max_acceleration;
    twist_limits.angular_max_deceleration = params_.angular.max_deceleration;
    twist_limiter_ = TwistLimiter(twist_limits);

    reset();

    velocity_command_subscriber_ = get_node()->create_subscription<TwistStamped>(
      DEFAULT_COMMAND_TOPIC, rclcpp::SystemDefaultsQoS(),
      [this](const std::shared_ptr<TwistStamped> msg) -> void {
        if ((msg->header.stamp.sec == 0) && (msg->header.stamp.nanosec == 0)) {
          RCLCPP_WARN_ONCE(
            get_node()->get_logger(),
            "Received TwistStamped with zero timestamp, setting it to current "
            "time, this message will only be shown once");
          msg->header.stamp = get_node()->get_clock()->now();
        }
        // Not the real-time thread, so it may wait for the lock instead of dropping the message
        received_velocity_msg_.set(*msg);
      });

    odometry_publisher_ = get_node()->create_publisher<nav_msgs::msg::Odometry>(
      DEFAULT_ODOMETRY_TOPIC, rclcpp::SystemDefaultsQoS());
    realtime_odometry_publisher_ =
      std::make_unique<realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>>(
        odometry_publisher_);

    // An empty tf_frame_prefix means: use the controller's namespace ("~")
    std::string tf_frame_prefix = params_.tf_frame_prefix;
    if (tf_frame_prefix.empty()) {
      tf_frame_prefix = "~";
    }
    const std::string tf_prefix =
      controller_interface::resolve_tf_prefix(tf_frame_prefix, get_node()->get_namespace());

    const auto odom_frame_id = tf_prefix + params_.odom;
    const auto base_frame_id = tf_prefix + params_.base_footprint;
    odometry_message_.header.frame_id = odom_frame_id;
    odometry_message_.child_frame_id = base_frame_id;

    odometry_message_.twist =
      geometry_msgs::msg::TwistWithCovariance(rosidl_runtime_cpp::MessageInitialization::ALL);

    for (std::size_t index = 0; index < NUM_DIMENSIONS; ++index) {
      const std::size_t diagonal_index = NUM_DIMENSIONS * index + index;
      odometry_message_.pose.covariance[diagonal_index] = params_.pose_covariance_diagonal[index];
      odometry_message_.twist.covariance[diagonal_index] = params_.twist_covariance_diagonal[index];
    }

    odometry_transform_publisher_ = get_node()->create_publisher<tf2_msgs::msg::TFMessage>(
      DEFAULT_TRANSFORM_TOPIC, rclcpp::SystemDefaultsQoS());
    realtime_odometry_transform_publisher_ =
      std::make_unique<realtime_tools::RealtimePublisher<tf2_msgs::msg::TFMessage>>(
        odometry_transform_publisher_);

    odometry_transform_message_.transforms.resize(1);
    odometry_transform_message_.transforms.front().header.frame_id = odom_frame_id;
    odometry_transform_message_.transforms.front().child_frame_id = base_frame_id;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger, "EXCEPTION DURING on_configure: %s", e.what());
    return CallbackReturn::ERROR;
  }

  return CallbackReturn::SUCCESS;
}

CallbackReturn ProximaSwerveController::on_activate(const rclcpp_lifecycle::State &)
{
  auto logger = get_node()->get_logger();

  std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>> wheel_commands;
  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>> wheel_states;
  std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>> steering_commands;
  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>> steering_states;
  wheel_commands.reserve(NUM_MODULES);
  wheel_states.reserve(NUM_MODULES);
  steering_commands.reserve(NUM_MODULES);
  steering_states.reserve(NUM_MODULES);

  const bool found_all =
    controller_interface::get_ordered_interfaces(
      command_interfaces_, wheel_joint_names_, HW_IF_VELOCITY, wheel_commands) &&
    controller_interface::get_ordered_interfaces(
      state_interfaces_, wheel_joint_names_, HW_IF_VELOCITY, wheel_states) &&
    controller_interface::get_ordered_interfaces(
      command_interfaces_, steering_joint_names_, HW_IF_POSITION, steering_commands) &&
    controller_interface::get_ordered_interfaces(
      state_interfaces_, steering_joint_names_, HW_IF_POSITION, steering_states);
  if (!found_all) {
    RCLCPP_ERROR(
      logger,
      "Could not find all wheel velocity and steering position interfaces. Expected %zu "
      "wheel and %zu steering joints.",
      NUM_MODULES, NUM_MODULES);
    return CallbackReturn::ERROR;
  }

  modules_.clear();
  for (std::size_t i = 0; i < NUM_MODULES; i++) {
    modules_.emplace_back(
      wheel_commands[i].get(), wheel_states[i].get(), steering_commands[i].get(),
      steering_states[i].get());

    // Homing starts where the steering is now, so nothing jumps
    const double steering_angle = modules_[i].get_steering_angle();
    if (!std::isfinite(steering_angle)) {
      RCLCPP_ERROR(logger, "Could not read the steering angle of the %s module", MODULE_LABELS[i]);
      modules_.clear();
      return CallbackReturn::ERROR;
    }
    previous_steering_angles_[i] = steering_angle;

    if (!modules_[i].set_command(0.0, steering_angle)) {
      RCLCPP_ERROR(logger, "Failed to set initial command for %s module", MODULE_LABELS[i]);
      modules_.clear();
      return CallbackReturn::ERROR;
    }
  }

  mode_ = Mode::kHoming;
  homing_elapsed_seconds_ = 0.0;
  restart_odometry_time_ = true;
  // The robot starts from standstill: the velocity ramp starts at 0
  twist_limiter_.reset();
  wheels_wait_ = false;
  steering_wait_seconds_ = 0.0;

  RCLCPP_INFO(
    logger, "Homing the steering to 0 at %.2f rad/s, driving starts when it is done.",
    params_.homing_velocity);
  return CallbackReturn::SUCCESS;
}

controller_interface::return_type ProximaSwerveController::update_reference_from_subscribers(
  const rclcpp::Time & time, const rclcpp::Duration & /*period*/)
{
  auto logger = get_node()->get_logger();

  auto current_ref_op = received_velocity_msg_.try_get();
  if (current_ref_op.has_value()) {
    command_msg_ = current_ref_op.value();
  }

  const auto age_of_last_command = time - command_msg_.header.stamp;
  // Brake if cmd_vel has timeout, override the stored command
  if (age_of_last_command > cmd_vel_timeout_) {
    for (auto & reference_interface : ordered_exported_reference_interfaces_) {
      if (!reference_interface->set_value(0.0)) {
        RCLCPP_WARN_THROTTLE(
          logger, *get_node()->get_clock(), 1000, "Failed to reset reference interface %s",
          reference_interface->get_name().c_str());
      }
    }
  } else if (
    std::isfinite(command_msg_.twist.linear.x) && std::isfinite(command_msg_.twist.linear.y) &&
    std::isfinite(command_msg_.twist.angular.z)) {
    const std::array<double, 3> new_reference = {
      {command_msg_.twist.linear.x, command_msg_.twist.linear.y, command_msg_.twist.angular.z}};
    for (std::size_t i = 0; i < new_reference.size(); i++) {
      if (!ordered_exported_reference_interfaces_[i]->set_value(new_reference[i])) {
        RCLCPP_WARN_THROTTLE(
          logger, *get_node()->get_clock(), 1000, "Failed to set reference interface %s",
          ordered_exported_reference_interfaces_[i]->get_name().c_str());
      }
    }
  } else {
    RCLCPP_WARN_SKIPFIRST_THROTTLE(
      logger, *get_node()->get_clock(),
      static_cast<rcutils_duration_value_t>(cmd_vel_timeout_.nanoseconds() / 1000000),
      "Command message contains NaNs. Not updating reference interfaces.");
  }

  return controller_interface::return_type::OK;
}

controller_interface::return_type ProximaSwerveController::update_and_write_commands(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  auto logger = get_node()->get_logger();

  // The modules only exist while the controller is active
  if (get_lifecycle_id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    return controller_interface::return_type::OK;
  }

  std::array<double, NUM_MODULES> measured_steering_angles{};  // NaN if not readable
  for (std::size_t i = 0; i < NUM_MODULES; i++) {
    measured_steering_angles[i] = modules_[i].get_steering_angle();
  }

  if (mode_ == Mode::kHoming) {
    update_homing(period, measured_steering_angles);
  }

  // Default: wheels stopped, steering at its last target (or on its homing ramp)
  std::array<WheelCommand, NUM_MODULES> wheel_command{};
  for (std::size_t i = 0; i < NUM_MODULES; i++) {
    wheel_command[i] = {previous_steering_angles_[i], 0.0, 0.0};
  }

  if (mode_ == Mode::kDriving) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double linear_x_cmd =
      ordered_exported_reference_interfaces_[0]->get_optional<double>().value_or(nan);
    const double linear_y_cmd =
      ordered_exported_reference_interfaces_[1]->get_optional<double>().value_or(nan);
    const double angular_cmd =
      ordered_exported_reference_interfaces_[2]->get_optional<double>().value_or(nan);

    // NaNs occur on initialization when the reference interfaces are not yet set
    if (std::isfinite(linear_x_cmd) && std::isfinite(linear_y_cmd) && std::isfinite(angular_cmd)) {
      const double dt = std::max(period.seconds(), 0.0);

      // Robot velocity ramp: all three axes together, so the command keeps its direction
      // (without linear.* / angular.* limits the command passes unchanged)
      const PlanarTwist ramp_before = twist_limiter_.last();
      const PlanarTwist twist = twist_limiter_.limit({linear_x_cmd, linear_y_cmd, angular_cmd}, dt);

      // If any wheel is too fast, slow all wheels down by the same factor,
      // so the robot keeps moving in the commanded direction.
      const auto wheel_speed_scale = [this](const std::array<WheelCommand, NUM_MODULES> & command) {
        double scale = 1.0;
        for (std::size_t i = 0; i < NUM_MODULES; i++) {
          const double wheel_speed = std::abs(command[i].drive_velocity);
          if (wheel_speed > max_wheel_speeds_[i]) {
            scale = std::min(scale, max_wheel_speeds_[i] / wheel_speed);
          }
        }
        return scale;
      };

      const auto target_command = swerve_drive_kinematics_.compute_wheel_commands(
        twist.linear_x, twist.linear_y, twist.angular_z, params_.wheel_radius);
      double velocity_limit_scale = wheel_speed_scale(target_command);

      // Steering inside its limits, wheel speed projected onto the measured wheel direction
      wheel_command = SwerveDriveKinematics::limit_wheel_commands(
        target_command, measured_steering_angles, previous_steering_angles_, steering_limits_,
        params_.min_wheel_speed);

      // While any steering joint is still far from its target, the robot does not speed up or
      // change its motion: it brakes along its current path (max_deceleration) and the steering
      // turns to the new targets. From standstill this means the wheels wait. A wheel that is far
      // from its target would push the robot in the direction it points at the moment.
      std::size_t worst_module = 0;
      for (std::size_t i = 1; i < NUM_MODULES; i++) {
        if (wheel_command[i].steering_error > wheel_command[worst_module].steering_error) {
          worst_module = i;
        }
      }
      const double worst_steering_error = wheel_command[worst_module].steering_error;
      // Hysteresis: once braking, go on until the error is clearly below the starting tolerance.
      // With a single tolerance the braking would switch on and off in every update, because
      // braking lets the steering catch up and speeding up moves its target away again.
      // NaN tolerance: never wait
      wheels_wait_ = worst_steering_error > (wheels_wait_ ? steering_resume_tolerance_
                                                          : params_.steering_alignment_tolerance);
      if (wheels_wait_) {
        // The ramp continues from the braked motion: no jump when the steering is there
        twist_limiter_.reset(ramp_before);
        const PlanarTwist braked = twist_limiter_.limit({}, dt);
        const auto braked_target = swerve_drive_kinematics_.compute_wheel_commands(
          braked.linear_x, braked.linear_y, braked.angular_z, params_.wheel_radius);
        const auto braked_command = SwerveDriveKinematics::limit_wheel_commands(
          braked_target, measured_steering_angles, previous_steering_angles_, steering_limits_,
          params_.min_wheel_speed);
        // Steering targets stay those of the new motion, wheel speeds come from the braked one
        for (std::size_t i = 0; i < NUM_MODULES; i++) {
          wheel_command[i].drive_velocity = braked_command[i].drive_velocity;
          wheel_command[i].drive_angular_velocity = braked_command[i].drive_angular_velocity;
        }
        velocity_limit_scale = wheel_speed_scale(braked_target);

        steering_wait_seconds_ += dt;
        if (steering_wait_seconds_ > STEERING_WAIT_WARNING_S) {
          RCLCPP_WARN_THROTTLE(
            logger, *get_node()->get_clock(), STEERING_WAIT_LOG_PERIOD_MS,
            "The wheels have been waiting %.1f s for the steering: the %s module is %.3f rad from "
            "its target (they drive again within %.3f rad).",
            steering_wait_seconds_, MODULE_LABELS[worst_module], worst_steering_error,
            steering_resume_tolerance_);
        }
      } else {
        steering_wait_seconds_ = 0.0;
      }

      // Steering speed limit: approach the new angle in steps (NaN: send it at once)
      const double max_steering_step = params_.steering_max_velocity * dt;

      for (std::size_t i = 0; i < NUM_MODULES; i++) {
        wheel_command[i].drive_velocity *= velocity_limit_scale;
        wheel_command[i].drive_angular_velocity *= velocity_limit_scale;
        if (std::isfinite(max_steering_step)) {
          wheel_command[i].steering_angle = move_towards(
            previous_steering_angles_[i], wheel_command[i].steering_angle, max_steering_step);
        }
        previous_steering_angles_[i] = wheel_command[i].steering_angle;
      }
    }
  }

  for (std::size_t i = 0; i < NUM_MODULES; i++) {
    if (!modules_[i].set_command(
          wheel_command[i].drive_angular_velocity, wheel_command[i].steering_angle)) {
      RCLCPP_WARN_THROTTLE(
        logger, *get_node()->get_clock(), 1000, "Failed to write command for %s module",
        MODULE_LABELS[i]);
    }
  }

  if (restart_odometry_time_) {
    previous_update_timestamp_ = time;
    restart_odometry_time_ = false;
  }
  const auto update_dt = time - previous_update_timestamp_;
  previous_update_timestamp_ = time;

  std::array<double, NUM_MODULES> wheel_speeds{};  // m/s
  std::array<double, NUM_MODULES> steering_angles{};
  for (std::size_t i = 0; i < NUM_MODULES; i++) {
    if (params_.open_loop) {
      wheel_speeds[i] = wheel_command[i].drive_velocity;
      steering_angles[i] = wheel_command[i].steering_angle;
    } else {
      // A value that could not be read must not break the odometry
      const double wheel_velocity = modules_[i].get_wheel_velocity();
      wheel_speeds[i] = std::isfinite(wheel_velocity) ? wheel_velocity * params_.wheel_radius : 0.0;
      steering_angles[i] = std::isfinite(measured_steering_angles[i])
                             ? measured_steering_angles[i]
                             : previous_steering_angles_[i];
    }
  }
  odometry_ =
    swerve_drive_kinematics_.update_odometry(wheel_speeds, steering_angles, update_dt.seconds());

  tf2::Quaternion orientation;
  orientation.setRPY(0.0, 0.0, odometry_.theta);

  if (realtime_odometry_publisher_) {
    odometry_message_.header.stamp = time;
    odometry_message_.pose.pose.position.x = odometry_.x;
    odometry_message_.pose.pose.position.y = odometry_.y;
    odometry_message_.pose.pose.orientation.x = orientation.x();
    odometry_message_.pose.pose.orientation.y = orientation.y();
    odometry_message_.pose.pose.orientation.z = orientation.z();
    odometry_message_.pose.pose.orientation.w = orientation.w();
    odometry_message_.twist.twist.linear.x = odometry_.vx;
    odometry_message_.twist.twist.linear.y = odometry_.vy;
    odometry_message_.twist.twist.angular.z = odometry_.wz;
    realtime_odometry_publisher_->try_publish(odometry_message_);
  }

  if (params_.enable_odom_tf && realtime_odometry_transform_publisher_) {
    auto & transform = odometry_transform_message_.transforms.front();
    transform.header.stamp = time;
    transform.transform.translation.x = odometry_.x;
    transform.transform.translation.y = odometry_.y;
    transform.transform.translation.z = 0.0;
    transform.transform.rotation.x = orientation.x();
    transform.transform.rotation.y = orientation.y();
    transform.transform.rotation.z = orientation.z();
    transform.transform.rotation.w = orientation.w();
    realtime_odometry_transform_publisher_->try_publish(odometry_transform_message_);
  }

  return controller_interface::return_type::OK;
}

void ProximaSwerveController::update_homing(
  const rclcpp::Duration & period, const std::array<double, NUM_MODULES> & measured_steering_angles)
{
  homing_elapsed_seconds_ += period.seconds();
  const double max_step = params_.homing_velocity * std::max(period.seconds(), 0.0);

  bool homed = true;
  double largest_error = 0.0;
  for (std::size_t i = 0; i < NUM_MODULES; i++) {
    previous_steering_angles_[i] = move_towards(previous_steering_angles_[i], 0.0, max_step);

    // NaN (steering not readable) never counts as homed
    const double error = std::abs(measured_steering_angles[i]);
    if (previous_steering_angles_[i] != 0.0 || !(error <= params_.homing_tolerance)) {
      homed = false;
    }
    if (std::isnan(error) || error > largest_error) {
      largest_error = error;
    }
  }

  if (homed) {
    mode_ = Mode::kDriving;
    RCLCPP_INFO(
      get_node()->get_logger(), "Steering homed in %.2f s, driving enabled.",
      homing_elapsed_seconds_);
    return;
  }

  if (homing_elapsed_seconds_ > params_.homing_timeout) {
    RCLCPP_ERROR_THROTTLE(
      get_node()->get_logger(), *get_node()->get_clock(), HOMING_ERROR_LOG_PERIOD_MS,
      "Steering homing not done after %.1f s (largest steering error %.3f rad, tolerance %.3f "
      "rad). The wheels stay stopped.",
      homing_elapsed_seconds_, largest_error, params_.homing_tolerance);
  }
}

CallbackReturn ProximaSwerveController::on_deactivate(const rclcpp_lifecycle::State &)
{
  halt();
  modules_.clear();
  return CallbackReturn::SUCCESS;
}

CallbackReturn ProximaSwerveController::on_cleanup(const rclcpp_lifecycle::State &)
{
  reset();
  return CallbackReturn::SUCCESS;
}

CallbackReturn ProximaSwerveController::on_error(const rclcpp_lifecycle::State &)
{
  reset();
  return CallbackReturn::SUCCESS;
}

void ProximaSwerveController::reset()
{
  velocity_command_subscriber_.reset();

  TwistStamped zero_twist;
  zero_twist.header.stamp = get_node()->get_clock()->now();
  command_msg_ = zero_twist;
  received_velocity_msg_.set(zero_twist);
}

void ProximaSwerveController::halt()
{
  // Stop the wheels. The steering stays at its last target: the hardware keeps sending the last
  // command after deactivation, and no homing happens here.
  for (std::size_t i = 0; i < modules_.size(); i++) {
    if (!modules_[i].set_command(0.0, previous_steering_angles_[i])) {
      RCLCPP_WARN(get_node()->get_logger(), "Failed to stop %s module", MODULE_LABELS[i]);
    }
  }
}

bool ProximaSwerveController::on_set_chained_mode(bool /*chained_mode*/) { return true; }

std::vector<hardware_interface::CommandInterface::SharedPtr>
ProximaSwerveController::on_export_reference_interfaces_list()
{
  const std::vector<std::string> reference_interface_names = {
    "/linear/x", "/linear/y", "/angular/z"};

  std::vector<hardware_interface::CommandInterface::SharedPtr> reference_interfaces;
  reference_interfaces.reserve(reference_interface_names.size());

  for (const auto & name : reference_interface_names) {
    auto reference_interface = std::make_shared<hardware_interface::CommandInterface>(
      get_node()->get_name() + name, hardware_interface::HW_IF_VELOCITY);
    if (!reference_interface->set_value(std::numeric_limits<double>::quiet_NaN())) {
      RCLCPP_ERROR(
        get_node()->get_logger(), "Failed to initialize reference interface %s",
        reference_interface->get_name().c_str());
    }
    reference_interfaces.push_back(reference_interface);
  }

  return reference_interfaces;
}

}  // namespace proxima_swerve_controller

PLUGINLIB_EXPORT_CLASS(
  proxima_swerve_controller::ProximaSwerveController,
  controller_interface::ChainableControllerInterface)
