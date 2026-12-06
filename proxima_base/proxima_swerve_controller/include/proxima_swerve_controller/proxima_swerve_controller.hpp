#pragma once

#include <memory>

#include "controller_interface/controller_interface.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "realtime_tools/realtime_buffer.hpp"

namespace proxima_swerve_controller
{

<<<<<<< HEAD
class ProximaSwerveController : public controller_interface::ControllerInterface
=======
class ProximaSwerveController
  : public controller_interface::ControllerInterface
>>>>>>> ec542ab (proxima_swerve_controller Piotrka z brancha swerve, przeniesiony do proxima_base)
{
public:
  controller_interface::CallbackReturn on_init() override;

  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

<<<<<<< HEAD
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;

  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
=======
  controller_interface::InterfaceConfiguration
  command_interface_configuration() const override;

  controller_interface::InterfaceConfiguration
  state_interface_configuration() const override;

  controller_interface::return_type update(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;
>>>>>>> ec542ab (proxima_swerve_controller Piotrka z brancha swerve, przeniesiony do proxima_base)

private:
  realtime_tools::RealtimeBuffer<geometry_msgs::msg::Twist> cmd_vel_buffer_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_subscription_;
};

<<<<<<< HEAD
}  // namespace proxima_swerve_controller
=======
}  // namespace proxima_swerve_controller
>>>>>>> ec542ab (proxima_swerve_controller Piotrka z brancha swerve, przeniesiony do proxima_base)
