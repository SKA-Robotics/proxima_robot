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
// Based on test_swerve_drive_controller.cpp from the swerve_drive_controller package
// (https://github.com/nitin2606/ros2_controllers, branch feature/swerve-drive-controller).
// Modified for the Proxima swerve controller: tests for steering homing, deactivation and
// steering limits added.

#include "test_proxima_swerve_controller.hpp"

#include <gtest/gtest.h>

#include <cmath>

#include "controller_interface/controller_interface_base.hpp"
#include "lifecycle_msgs/msg/state.hpp"

using lifecycle_msgs::msg::State;

namespace proxima_swerve_controller
{

namespace
{
constexpr double PI = 3.14159265358979323846;
}  // namespace

class ProximaSwerveControllerTest
: public ProximaSwerveControllerFixture<TestableProximaSwerveController>
{
protected:
  void activate_controller(rclcpp::executors::SingleThreadedExecutor & executor)
  {
    executor.add_node(controller_->get_node()->get_node_base_interface());
    ASSERT_EQ(controller_->get_node()->configure().id(), State::PRIMARY_STATE_INACTIVE);
    assignResources();
    ASSERT_EQ(controller_->get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
    waitForSetup();
  }

  void run_update(const rclcpp::Time & time)
  {
    const auto period = rclcpp::Duration::from_seconds(0.01);
    ASSERT_EQ(
      controller_->update_reference_from_subscribers(time, period),
      controller_interface::return_type::OK);
    ASSERT_EQ(
      controller_->update_and_write_commands(time, period), controller_interface::return_type::OK);
  }

  // Sends a command stamped at 10 s and runs one update right after it
  void send_command_and_update(
    rclcpp::executors::SingleThreadedExecutor & executor, double vx, double vy, double wz)
  {
    publish_twist_timestamped(command_time_, vx, vy, wz);
    controller_->wait_for_twist(executor);
    run_update(command_time_ + rclcpp::Duration::from_seconds(0.01));
  }

  // Command interfaces are ordered: 4 wheel velocities, then 4 steering positions
  double wheel_command(size_t i) { return command_itfs_[i]->get_optional().value(); }
  double steering_command(size_t i) { return command_itfs_[4 + i]->get_optional().value(); }

  const rclcpp::Time command_time_{10, 0, RCL_ROS_TIME};
};

// cppcheck-suppress syntaxError
TEST_F(ProximaSwerveControllerTest, init_fails_without_parameters)
{
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = controller_name_;
  params.robot_description = urdf_;
  params.update_rate = 0;
  params.node_namespace = "";
  params.node_options = controller_->define_custom_node_options();
  const auto ret = controller_->init(params);
  ASSERT_EQ(ret, controller_interface::return_type::OK);
}

TEST_F(ProximaSwerveControllerTest, configure_fails_with_missing_wheels)
{
  std::vector<std::string> wheel_joints = {"front_left_wheel_joint", "front_right_wheel_joint"};
  std::vector<std::string> steering_joints = {"front_left_axle_joint", "front_right_axle_joint"};
  ASSERT_EQ(InitController(wheel_joints, steering_joints), controller_interface::return_type::OK);

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_ERROR);
}

TEST_F(ProximaSwerveControllerTest, configure_succeeds_no_namespace)
{
  ASSERT_EQ(InitController(), controller_interface::return_type::OK);

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);

  auto command_interfaces = controller_->command_interface_configuration();
  ASSERT_EQ(
    command_interfaces.names.size(), wheel_joint_names_.size() + steering_joint_names_.size());
  for (size_t i = 0; i < wheel_joint_names_.size(); ++i) {
    EXPECT_EQ(command_interfaces.names[i], wheel_joint_names_[i] + "/" + HW_IF_VELOCITY);
  }
  for (size_t i = 0; i < steering_joint_names_.size(); ++i) {
    EXPECT_EQ(
      command_interfaces.names[i + wheel_joint_names_.size()],
      steering_joint_names_[i] + "/" + HW_IF_POSITION);
  }
  EXPECT_EQ(
    command_interfaces.type, controller_interface::interface_configuration_type::INDIVIDUAL);

  auto state_interfaces = controller_->state_interface_configuration();
  ASSERT_EQ(
    state_interfaces.names.size(), wheel_joint_names_.size() + steering_joint_names_.size());
  for (size_t i = 0; i < wheel_joint_names_.size(); ++i) {
    EXPECT_EQ(state_interfaces.names[i], wheel_joint_names_[i] + "/" + HW_IF_VELOCITY);
  }
  for (size_t i = 0; i < steering_joint_names_.size(); ++i) {
    EXPECT_EQ(
      state_interfaces.names[i + wheel_joint_names_.size()],
      steering_joint_names_[i] + "/" + HW_IF_POSITION);
  }
  EXPECT_EQ(state_interfaces.type, controller_interface::interface_configuration_type::INDIVIDUAL);
}

TEST_F(ProximaSwerveControllerTest, configure_succeeds_with_namespace)
{
  std::string test_namespace = "/test_namespace";
  ASSERT_EQ(
    InitController(wheel_joint_names_, steering_joint_names_, {}, test_namespace),
    controller_interface::return_type::OK);

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
}

TEST_F(ProximaSwerveControllerTest, configure_succeeds_tf_prefix_no_namespace)
{
  ASSERT_EQ(
    InitController(
      wheel_joint_names_, steering_joint_names_,
      {rclcpp::Parameter("tf_frame_prefix", rclcpp::ParameterValue("test_prefix"))}),
    controller_interface::return_type::OK);

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);

  const auto & odom_msg = controller_->get_odometry_message();
  ASSERT_EQ(odom_msg.header.frame_id, "test_prefix/odom");
  ASSERT_EQ(odom_msg.child_frame_id, "test_prefix/base_footprint");
}

TEST_F(ProximaSwerveControllerTest, configure_succeeds_tf_blank_prefix_no_namespace)
{
  ASSERT_EQ(
    InitController(
      wheel_joint_names_, steering_joint_names_,
      {rclcpp::Parameter("tf_frame_prefix", rclcpp::ParameterValue(""))}),
    controller_interface::return_type::OK);

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);

  const auto & odom_msg = controller_->get_odometry_message();
  ASSERT_EQ(odom_msg.header.frame_id, "odom");
  ASSERT_EQ(odom_msg.child_frame_id, "base_footprint");
}

TEST_F(ProximaSwerveControllerTest, configure_succeeds_tf_prefix_set_namespace)
{
  ASSERT_EQ(
    InitController(
      wheel_joint_names_, steering_joint_names_,
      {rclcpp::Parameter("tf_frame_prefix", rclcpp::ParameterValue("test_prefix"))},
      "/test_namespace"),
    controller_interface::return_type::OK);

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);

  const auto & odom_msg = controller_->get_odometry_message();
  ASSERT_EQ(odom_msg.header.frame_id, "test_prefix/odom");
  ASSERT_EQ(odom_msg.child_frame_id, "test_prefix/base_footprint");
}

TEST_F(ProximaSwerveControllerTest, configure_succeeds_tf_blank_prefix_set_namespace)
{
  ASSERT_EQ(
    InitController(
      wheel_joint_names_, steering_joint_names_,
      {rclcpp::Parameter("tf_frame_prefix", rclcpp::ParameterValue(""))}, "/test_namespace"),
    controller_interface::return_type::OK);

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);

  const auto & odom_msg = controller_->get_odometry_message();
  ASSERT_EQ(odom_msg.header.frame_id, "test_namespace/odom");
  ASSERT_EQ(odom_msg.child_frame_id, "test_namespace/base_footprint");
}

TEST_F(ProximaSwerveControllerTest, configure_succeeds_tf_tilde_prefix_set_namespace)
{
  ASSERT_EQ(
    InitController(
      wheel_joint_names_, steering_joint_names_,
      {rclcpp::Parameter("tf_frame_prefix", rclcpp::ParameterValue("~/test_prefix"))},
      "/test_namespace"),
    controller_interface::return_type::OK);

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);

  const auto & odom_msg = controller_->get_odometry_message();
  ASSERT_EQ(odom_msg.header.frame_id, "test_namespace/test_prefix/odom");
  ASSERT_EQ(odom_msg.child_frame_id, "test_namespace/test_prefix/base_footprint");
}

TEST_F(ProximaSwerveControllerTest, activate_fails_without_resources_assigned)
{
  ASSERT_EQ(InitController(), controller_interface::return_type::OK);

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_ERROR);
}

TEST_F(ProximaSwerveControllerTest, activate_succeeds_with_resources_assigned)
{
  ASSERT_EQ(InitController(), controller_interface::return_type::OK);

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  assignResources();
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
}

TEST_F(ProximaSwerveControllerTest, activate_fails_when_steering_cannot_be_read)
{
  steering_pos_states_[2] = std::numeric_limits<double>::quiet_NaN();
  ASSERT_EQ(InitController(), controller_interface::return_type::OK);

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  assignResources();
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_ERROR);
}

TEST_F(ProximaSwerveControllerTest, deactivate_then_activate)
{
  ASSERT_EQ(InitController(), controller_interface::return_type::OK);
  rclcpp::executors::SingleThreadedExecutor executor;
  activate_controller(executor);

  // The steering is already at 0, so homing ends in the first update and the robot drives
  send_command_and_update(executor, 1.0, 0.0, 0.0);
  for (size_t i = 0; i < 4; i++) {
    EXPECT_DOUBLE_EQ(wheel_command(i), 10.0);
    EXPECT_DOUBLE_EQ(steering_command(i), 0.0);
  }

  auto state = controller_->get_node()->deactivate();
  ASSERT_EQ(state.id(), State::PRIMARY_STATE_INACTIVE);
  run_update(command_time_ + rclcpp::Duration::from_seconds(0.02));
  for (size_t i = 0; i < command_itfs_.size(); i++) {
    EXPECT_EQ(command_itfs_[i]->get_optional().value(), 0.0);
  }

  state = controller_->get_node()->activate();
  ASSERT_EQ(State::PRIMARY_STATE_ACTIVE, state.id());
  waitForSetup();
  EXPECT_TRUE(controller_->is_homing());
  for (size_t i = 0; i < command_itfs_.size(); i++) {
    EXPECT_EQ(command_itfs_[i]->get_optional().value(), 0.0);
  }

  send_command_and_update(executor, 1.0, 0.0, 0.0);
  for (size_t i = 0; i < 4; i++) {
    EXPECT_DOUBLE_EQ(wheel_command(i), 10.0);
    EXPECT_DOUBLE_EQ(steering_command(i), 0.0);
  }

  state = controller_->get_node()->deactivate();
  ASSERT_EQ(state.id(), State::PRIMARY_STATE_INACTIVE);
  state = controller_->get_node()->cleanup();
  ASSERT_EQ(State::PRIMARY_STATE_UNCONFIGURED, state.id());
  executor.cancel();
}

TEST_F(ProximaSwerveControllerTest, command_with_zero_timestamp_is_accepted_with_warning)
{
  ASSERT_EQ(InitController(), controller_interface::return_type::OK);
  rclcpp::executors::SingleThreadedExecutor executor;
  activate_controller(executor);

  publish_twist_timestamped(rclcpp::Time(0, 0, RCL_ROS_TIME), 1.0, 0.0, 0.0);
  controller_->wait_for_twist(executor);

  // The stamp is replaced by the time of arrival, so the command is not too old
  run_update(rclcpp::Time(0, 0, RCL_ROS_TIME));
  for (size_t i = 0; i < 4; i++) {
    EXPECT_DOUBLE_EQ(wheel_command(i), 10.0);
    EXPECT_DOUBLE_EQ(steering_command(i), 0.0);
  }
}

TEST_F(ProximaSwerveControllerTest, homing_moves_steering_to_zero_before_driving)
{
  steering_pos_states_ = {1.0, -0.5, 0.0, 0.2};
  ASSERT_EQ(
    InitController(
      wheel_joint_names_, steering_joint_names_,
      {rclcpp::Parameter("homing_velocity", rclcpp::ParameterValue(0.5))}),
    controller_interface::return_type::OK);
  rclcpp::executors::SingleThreadedExecutor executor;
  activate_controller(executor);

  // Activation holds the steering where it is and stops the wheels
  for (size_t i = 0; i < 4; i++) {
    EXPECT_DOUBLE_EQ(steering_command(i), steering_pos_states_[i]);
    EXPECT_DOUBLE_EQ(wheel_command(i), 0.0);
  }

  // First update: every steering target moves 0.5 rad/s * 0.01 s = 0.005 rad towards 0,
  // the drive command is ignored
  send_command_and_update(executor, 1.0, 0.0, 0.0);
  EXPECT_NEAR(steering_command(0), 0.995, 1e-12);
  EXPECT_NEAR(steering_command(1), -0.495, 1e-12);
  EXPECT_NEAR(steering_command(2), 0.0, 1e-12);
  EXPECT_NEAR(steering_command(3), 0.195, 1e-12);
  for (size_t i = 0; i < 4; i++) {
    EXPECT_DOUBLE_EQ(wheel_command(i), 0.0);
  }
  EXPECT_TRUE(controller_->is_homing());

  // After more than 2 s all targets are 0, but the measured steering has not moved yet
  for (int step = 0; step < 250; step++) {
    run_update(command_time_ + rclcpp::Duration::from_seconds(0.01));
  }
  for (size_t i = 0; i < 4; i++) {
    EXPECT_EQ(steering_command(i), 0.0);
    EXPECT_DOUBLE_EQ(wheel_command(i), 0.0);
  }
  EXPECT_TRUE(controller_->is_homing());

  // Once the steering is measured at 0, homing ends and the same update drives
  for (size_t i = 0; i < 4; i++) {
    set_steering_state(i, 0.01);
  }
  run_update(command_time_ + rclcpp::Duration::from_seconds(0.01));
  EXPECT_FALSE(controller_->is_homing());
  for (size_t i = 0; i < 4; i++) {
    EXPECT_NEAR(wheel_command(i), 10.0 * std::cos(0.01), 1e-9);
    EXPECT_DOUBLE_EQ(steering_command(i), 0.0);
  }
}

TEST_F(ProximaSwerveControllerTest, deactivate_stops_wheels_and_keeps_steering)
{
  ASSERT_EQ(InitController(), controller_interface::return_type::OK);
  rclcpp::executors::SingleThreadedExecutor executor;
  activate_controller(executor);

  // Diagonal: all wheels at 45 degrees
  send_command_and_update(executor, 0.3, 0.3, 0.0);
  for (size_t i = 0; i < 4; i++) {
    EXPECT_NEAR(steering_command(i), PI / 4.0, 1e-9);
    EXPECT_GT(wheel_command(i), 0.0);
  }

  ASSERT_EQ(controller_->get_node()->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  for (size_t i = 0; i < 4; i++) {
    EXPECT_NEAR(steering_command(i), PI / 4.0, 1e-9);
    EXPECT_DOUBLE_EQ(wheel_command(i), 0.0);
  }
}

TEST_F(ProximaSwerveControllerTest, sideways_noise_keeps_steering_at_the_limit)
{
  ASSERT_EQ(InitController(), controller_interface::return_type::OK);
  rclcpp::executors::SingleThreadedExecutor executor;
  activate_controller(executor);
  run_update(command_time_);  // homing done, steering measured at 0
  ASSERT_FALSE(controller_->is_homing());

  // The wheels already point sideways (88 degrees), the command is sideways with a bit of backward
  for (size_t i = 0; i < 4; i++) {
    set_steering_state(i, 88.0 * PI / 180.0);
  }
  send_command_and_update(executor, -0.025, 0.5, 0.0);  // about 92.9 degrees

  for (size_t i = 0; i < 4; i++) {
    EXPECT_NEAR(steering_command(i), PI / 2.0, 1e-9);  // at the limit, no flip to -87 degrees
    EXPECT_GT(wheel_command(i), 0.0);
  }
}

TEST_F(ProximaSwerveControllerTest, steering_stays_inside_the_limits)
{
  ASSERT_EQ(
    InitController(
      wheel_joint_names_, steering_joint_names_,
      {rclcpp::Parameter("steering_min_angle", rclcpp::ParameterValue(-PI / 2.0)),
       rclcpp::Parameter("steering_max_angle", rclcpp::ParameterValue(PI / 2.0))}),
    controller_interface::return_type::OK);
  rclcpp::executors::SingleThreadedExecutor executor;
  activate_controller(executor);

  // Backward while turning: without limits some wheels would point backward
  send_command_and_update(executor, -0.5, 0.2, 0.8);
  for (size_t i = 0; i < 4; i++) {
    EXPECT_GE(steering_command(i), -PI / 2.0 - 1e-9);
    EXPECT_LE(steering_command(i), PI / 2.0 + 1e-9);
  }
}

TEST_F(ProximaSwerveControllerTest, speed_limit_slows_down_too_fast_command)
{
  ASSERT_EQ(InitController(), controller_interface::return_type::OK);
  rclcpp::executors::SingleThreadedExecutor executor;
  activate_controller(executor);

  // 5 m/s forward, but every wheel is limited to 2 m/s (default) -> 2 m/s / 0.1 m = 20 rad/s
  send_command_and_update(executor, 5.0, 0.0, 0.0);

  for (size_t i = 0; i < 4; i++) {
    EXPECT_NEAR(wheel_command(i), 20.0, 1e-9);
    EXPECT_NEAR(steering_command(i), 0.0, 1e-9);
  }
}

TEST_F(ProximaSwerveControllerTest, speed_limit_works_when_driving_backward)
{
  ASSERT_EQ(InitController(), controller_interface::return_type::OK);
  rclcpp::executors::SingleThreadedExecutor executor;
  activate_controller(executor);

  // Backward: the wheels stay at 0 rad and spin backward, still limited to 2 m/s -> -20 rad/s
  send_command_and_update(executor, -5.0, 0.0, 0.0);

  for (size_t i = 0; i < 4; i++) {
    EXPECT_NEAR(wheel_command(i), -20.0, 1e-9);
    EXPECT_NEAR(std::abs(steering_command(i)), 0.0, 1e-9);
  }
}

TEST_F(ProximaSwerveControllerTest, speed_limit_slows_all_wheels_by_same_factor)
{
  // Only the front left wheel has a lower limit of 1 m/s
  ASSERT_EQ(
    InitController(
      wheel_joint_names_, steering_joint_names_,
      {rclcpp::Parameter("front_left_velocity_threshold", rclcpp::ParameterValue(1.0))}),
    controller_interface::return_type::OK);
  rclcpp::executors::SingleThreadedExecutor executor;
  activate_controller(executor);

  // 1.5 m/s is too fast for the front left wheel, so all wheels slow down to 1 m/s -> 10 rad/s
  send_command_and_update(executor, 1.5, 0.0, 0.0);

  for (size_t i = 0; i < 4; i++) {
    EXPECT_NEAR(wheel_command(i), 10.0, 1e-9);
  }
}

TEST_F(ProximaSwerveControllerTest, robot_stops_when_command_is_too_old)
{
  ASSERT_EQ(InitController(), controller_interface::return_type::OK);
  rclcpp::executors::SingleThreadedExecutor executor;
  activate_controller(executor);

  // The command is sent at 10 s, the timeout is 0.5 s
  publish_twist_timestamped(command_time_, 1.0, 0.0, 0.0);
  controller_->wait_for_twist(executor);

  // At 10.1 s the command is still fresh: 1 m/s / 0.1 m = 10 rad/s
  run_update(command_time_ + rclcpp::Duration::from_seconds(0.1));
  for (size_t i = 0; i < 4; i++) {
    EXPECT_NEAR(wheel_command(i), 10.0, 1e-9);
  }

  // At 11 s the command is too old, so the wheels stop and the steering stays
  run_update(command_time_ + rclcpp::Duration::from_seconds(1.0));
  for (size_t i = 0; i < 4; i++) {
    EXPECT_NEAR(wheel_command(i), 0.0, 1e-9);
    EXPECT_NEAR(steering_command(i), 0.0, 1e-9);
  }
}

TEST_F(ProximaSwerveControllerTest, negative_limit_is_rejected)
{
  ASSERT_EQ(
    InitController(
      wheel_joint_names_, steering_joint_names_,
      {rclcpp::Parameter("linear.max_acceleration", rclcpp::ParameterValue(-0.5))}),
    controller_interface::return_type::ERROR);
}

TEST_F(ProximaSwerveControllerTest, twist_ramp_speeds_the_wheels_up_gradually)
{
  ASSERT_EQ(
    InitController(
      wheel_joint_names_, steering_joint_names_,
      {rclcpp::Parameter("linear.max_acceleration", rclcpp::ParameterValue(0.5))}),
    controller_interface::return_type::OK);
  rclcpp::executors::SingleThreadedExecutor executor;
  activate_controller(executor);

  // 0.5 m/s^2 * 0.01 s = 0.005 m/s per update, 0.005 m/s / 0.1 m = 0.05 rad/s
  send_command_and_update(executor, 1.0, 0.0, 0.0);
  for (size_t i = 0; i < 4; i++) {
    EXPECT_NEAR(wheel_command(i), 0.05, 1e-9);
  }
  run_update(command_time_ + rclcpp::Duration::from_seconds(0.02));
  for (size_t i = 0; i < 4; i++) {
    EXPECT_NEAR(wheel_command(i), 0.10, 1e-9);
  }
}

TEST_F(ProximaSwerveControllerTest, twist_ramp_keeps_the_steering_of_the_full_command)
{
  // The turn could ramp much faster than the forward speed, but the axes ramp together
  ASSERT_EQ(
    InitController(
      wheel_joint_names_, steering_joint_names_,
      {rclcpp::Parameter("linear.max_acceleration", rclcpp::ParameterValue(0.5)),
       rclcpp::Parameter("angular.max_acceleration", rclcpp::ParameterValue(10.0))}),
    controller_interface::return_type::OK);
  rclcpp::executors::SingleThreadedExecutor executor;
  activate_controller(executor);

  send_command_and_update(executor, 0.5, 0.0, 0.5);

  // Already at the first, tiny step (1 % of the command) every wheel points where the full
  // command needs it. The wheel speed is projected onto the measured steering, still at 0.
  SwerveDriveKinematics kinematics;
  kinematics.calculate_wheel_position(0.85, 0.75);
  const auto full_command = kinematics.compute_wheel_commands(0.5, 0.0, 0.5, 0.1);
  for (size_t i = 0; i < 4; i++) {
    const double angle = full_command[i].steering_angle;
    EXPECT_NEAR(steering_command(i), angle, 1e-9);
    EXPECT_NEAR(
      wheel_command(i), full_command[i].drive_angular_velocity / 100.0 * std::cos(angle), 1e-9);
  }
}

TEST_F(ProximaSwerveControllerTest, twist_ramp_brakes_with_the_deceleration_limit_after_timeout)
{
  // No acceleration limit: the robot gets to 1 m/s at once, but brakes at 1 m/s^2
  ASSERT_EQ(
    InitController(
      wheel_joint_names_, steering_joint_names_,
      {rclcpp::Parameter("linear.max_deceleration", rclcpp::ParameterValue(1.0))}),
    controller_interface::return_type::OK);
  rclcpp::executors::SingleThreadedExecutor executor;
  activate_controller(executor);

  publish_twist_timestamped(command_time_, 1.0, 0.0, 0.0);
  controller_->wait_for_twist(executor);
  run_update(command_time_ + rclcpp::Duration::from_seconds(0.1));
  for (size_t i = 0; i < 4; i++) {
    EXPECT_NEAR(wheel_command(i), 10.0, 1e-9);
  }

  // The command is too old: 1 m/s^2 * 0.01 s = 0.01 m/s less per update
  run_update(command_time_ + rclcpp::Duration::from_seconds(1.0));
  for (size_t i = 0; i < 4; i++) {
    EXPECT_NEAR(wheel_command(i), 9.9, 1e-9);
  }
  run_update(command_time_ + rclcpp::Duration::from_seconds(1.01));
  for (size_t i = 0; i < 4; i++) {
    EXPECT_NEAR(wheel_command(i), 9.8, 1e-9);
  }
}

TEST_F(ProximaSwerveControllerTest, steering_speed_limit_turns_the_steering_in_steps)
{
  ASSERT_EQ(
    InitController(
      wheel_joint_names_, steering_joint_names_,
      {rclcpp::Parameter("steering_max_velocity", rclcpp::ParameterValue(1.0))}),
    controller_interface::return_type::OK);
  rclcpp::executors::SingleThreadedExecutor executor;
  activate_controller(executor);

  // Sideways: the target is 90 degrees, but the steering may move 1 rad/s * 0.01 s per update
  send_command_and_update(executor, 0.0, 0.5, 0.0);
  for (size_t i = 0; i < 4; i++) {
    EXPECT_NEAR(steering_command(i), 0.01, 1e-9);
  }
  run_update(command_time_ + rclcpp::Duration::from_seconds(0.02));
  for (size_t i = 0; i < 4; i++) {
    EXPECT_NEAR(steering_command(i), 0.02, 1e-9);
  }

  // When the steering is close, the last step ends exactly at the target
  for (size_t i = 0; i < 4; i++) {
    set_steering_state(i, PI / 2.0);
  }
  for (int step = 0; step < 200; step++) {
    run_update(command_time_ + rclcpp::Duration::from_seconds(0.03));
  }
  for (size_t i = 0; i < 4; i++) {
    EXPECT_NEAR(steering_command(i), PI / 2.0, 1e-9);
  }
}

TEST_F(ProximaSwerveControllerTest, wheels_wait_until_the_steering_is_aligned)
{
  ASSERT_EQ(
    InitController(
      wheel_joint_names_, steering_joint_names_,
      {rclcpp::Parameter("steering_alignment_tolerance", rclcpp::ParameterValue(0.26))}),
    controller_interface::return_type::OK);
  rclcpp::executors::SingleThreadedExecutor executor;
  activate_controller(executor);

  // Sideways from straight wheels: the steering gets its target, the wheels stay
  send_command_and_update(executor, 0.0, 0.5, 0.0);
  for (size_t i = 0; i < 4; i++) {
    EXPECT_NEAR(steering_command(i), PI / 2.0, 1e-9);
    EXPECT_NEAR(wheel_command(i), 0.0, 1e-9);
  }

  // 0.2 rad before the target is inside the tolerance: the wheels drive, projected
  for (size_t i = 0; i < 4; i++) {
    set_steering_state(i, PI / 2.0 - 0.2);
  }
  run_update(command_time_ + rclcpp::Duration::from_seconds(0.02));
  for (size_t i = 0; i < 4; i++) {
    EXPECT_NEAR(wheel_command(i), 5.0 * std::cos(0.2), 1e-9);
  }
}

TEST_F(ProximaSwerveControllerTest, waiting_ends_within_the_resume_tolerance)
{
  ASSERT_EQ(
    InitController(
      wheel_joint_names_, steering_joint_names_,
      {rclcpp::Parameter("steering_alignment_tolerance", rclcpp::ParameterValue(0.26)),
       rclcpp::Parameter("steering_resume_tolerance", rclcpp::ParameterValue(0.17))}),
    controller_interface::return_type::OK);
  rclcpp::executors::SingleThreadedExecutor executor;
  activate_controller(executor);

  const auto expect_wheels_with_steering_error = [this](double error, double wheel_velocity) {
    for (size_t i = 0; i < 4; i++) {
      set_steering_state(i, PI / 2.0 - error);
    }
    run_update(command_time_ + rclcpp::Duration::from_seconds(0.02));
    for (size_t i = 0; i < 4; i++) {
      EXPECT_NEAR(wheel_command(i), wheel_velocity, 1e-9) << "steering error " << error;
    }
  };

  // Sideways from straight wheels: the wheels wait
  send_command_and_update(executor, 0.0, 0.5, 0.0);
  expect_wheels_with_steering_error(0.3, 0.0);
  // Between the tolerances: still waiting
  expect_wheels_with_steering_error(0.2, 0.0);
  // Within the resume tolerance: the wheels drive, projected
  expect_wheels_with_steering_error(0.1, 5.0 * std::cos(0.1));
  // Between the tolerances again: no new braking
  expect_wheels_with_steering_error(0.2, 5.0 * std::cos(0.2));
  // Above the alignment tolerance: braking starts again (without a ramp: at once)
  expect_wheels_with_steering_error(0.3, 0.0);
}

TEST_F(ProximaSwerveControllerTest, resume_tolerance_above_the_alignment_tolerance_is_rejected)
{
  ASSERT_EQ(
    InitController(
      wheel_joint_names_, steering_joint_names_,
      {rclcpp::Parameter("steering_alignment_tolerance", rclcpp::ParameterValue(0.26)),
       rclcpp::Parameter("steering_resume_tolerance", rclcpp::ParameterValue(0.3))}),
    controller_interface::return_type::OK);

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_ERROR);
}

TEST_F(ProximaSwerveControllerTest, one_misaligned_steering_keeps_all_wheels_at_standstill)
{
  ASSERT_EQ(
    InitController(
      wheel_joint_names_, steering_joint_names_,
      {rclcpp::Parameter("steering_alignment_tolerance", rclcpp::ParameterValue(0.26))}),
    controller_interface::return_type::OK);
  rclcpp::executors::SingleThreadedExecutor executor;
  activate_controller(executor);
  run_update(command_time_);  // homing done, steering measured at 0
  ASSERT_FALSE(controller_->is_homing());

  // Starting with the rear left steering 0.5 rad off: no wheel drives, the others would drag it
  set_steering_state(2, 0.5);
  send_command_and_update(executor, 1.0, 0.0, 0.0);
  for (size_t i = 0; i < 4; i++) {
    EXPECT_NEAR(wheel_command(i), 0.0, 1e-9);
  }

  // 0.1 rad off is inside the tolerance: all wheels drive
  set_steering_state(2, 0.1);
  run_update(command_time_ + rclcpp::Duration::from_seconds(0.02));
  EXPECT_NEAR(wheel_command(0), 10.0, 1e-9);
  EXPECT_NEAR(wheel_command(1), 10.0, 1e-9);
  EXPECT_NEAR(wheel_command(2), 10.0 * std::cos(0.1), 1e-9);
  EXPECT_NEAR(wheel_command(3), 10.0, 1e-9);
}

TEST_F(ProximaSwerveControllerTest, robot_brakes_while_a_steering_is_far_from_its_target)
{
  ASSERT_EQ(
    InitController(
      wheel_joint_names_, steering_joint_names_,
      {rclcpp::Parameter("steering_alignment_tolerance", rclcpp::ParameterValue(0.26)),
       rclcpp::Parameter("linear.max_acceleration", rclcpp::ParameterValue(0.5)),
       rclcpp::Parameter("linear.max_deceleration", rclcpp::ParameterValue(1.0))}),
    controller_interface::return_type::OK);
  rclcpp::executors::SingleThreadedExecutor executor;
  activate_controller(executor);
  run_update(command_time_);  // homing done, steering measured at 0
  ASSERT_FALSE(controller_->is_homing());

  // 0.1 m/s forward after 20 updates of 0.005 m/s
  send_command_and_update(executor, 0.1, 0.0, 0.0);
  for (int step = 1; step < 20; step++) {
    run_update(command_time_ + rclcpp::Duration::from_seconds(0.02));
  }
  for (size_t i = 0; i < 4; i++) {
    EXPECT_NEAR(wheel_command(i), 1.0, 1e-9);
  }

  // Rear left steering is 0.5 rad off: no sudden stop, the robot brakes at 1 m/s^2
  // (0.01 m/s per update) and every wheel gets the projection onto its own direction
  set_steering_state(2, 0.5);
  run_update(command_time_ + rclcpp::Duration::from_seconds(0.02));
  EXPECT_NEAR(wheel_command(0), 0.9, 1e-9);
  EXPECT_NEAR(wheel_command(1), 0.9, 1e-9);
  EXPECT_NEAR(wheel_command(2), 0.9 * std::cos(0.5), 1e-9);
  EXPECT_NEAR(wheel_command(3), 0.9, 1e-9);
  run_update(command_time_ + rclcpp::Duration::from_seconds(0.02));
  EXPECT_NEAR(wheel_command(0), 0.8, 1e-9);

  // The steering is back: the ramp speeds up again from the braked speed (0.08 + 0.005 m/s)
  set_steering_state(2, 0.0);
  run_update(command_time_ + rclcpp::Duration::from_seconds(0.02));
  for (size_t i = 0; i < 4; i++) {
    EXPECT_NEAR(wheel_command(i), 0.85, 1e-9);
  }
}

TEST_F(ProximaSwerveControllerTest, twist_ramp_waits_while_the_wheels_wait)
{
  ASSERT_EQ(
    InitController(
      wheel_joint_names_, steering_joint_names_,
      {rclcpp::Parameter("steering_alignment_tolerance", rclcpp::ParameterValue(0.26)),
       rclcpp::Parameter("linear.max_acceleration", rclcpp::ParameterValue(0.5))}),
    controller_interface::return_type::OK);
  rclcpp::executors::SingleThreadedExecutor executor;
  activate_controller(executor);

  // Half a second of waiting for the steering
  send_command_and_update(executor, 0.0, 1.0, 0.0);
  for (int step = 0; step < 50; step++) {
    run_update(command_time_ + rclcpp::Duration::from_seconds(0.02));
  }
  for (size_t i = 0; i < 4; i++) {
    EXPECT_NEAR(wheel_command(i), 0.0, 1e-9);
  }

  // The steering is there: the wheels start with the first ramp step (0.05 rad/s),
  // not with the 0.25 m/s the ramp would have reached in the meantime
  for (size_t i = 0; i < 4; i++) {
    set_steering_state(i, PI / 2.0);
  }
  run_update(command_time_ + rclcpp::Duration::from_seconds(0.03));
  for (size_t i = 0; i < 4; i++) {
    EXPECT_NEAR(wheel_command(i), 0.05, 1e-9);
  }
}

}  // namespace proxima_swerve_controller

int main(int argc, char ** argv)
{
  // rclcpp is initialized in SetUpTestCase of the test fixture
  ::testing::InitGoogleMock(&argc, argv);
  return RUN_ALL_TESTS();
}
