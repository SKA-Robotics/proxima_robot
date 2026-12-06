#include "proxima_swerve_controller/proxima_swerve_controller.hpp"

<<<<<<< HEAD
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

#include "pluginlib/class_list_macros.hpp"

=======
#include "pluginlib/class_list_macros.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

#include "pluginlib/class_list_macros.hpp"

>>>>>>> ec542ab (proxima_swerve_controller Piotrka z brancha swerve, przeniesiony do proxima_base)
namespace proxima_swerve_controller
{

namespace
{

constexpr double wheel_radius = 0.12;

constexpr std::array<std::array<double, 2>, 4> wheel_positions = {{
  {{0.48, -0.345}},   // front_right
  {{0.48, 0.345}},    // front_left
  {{-0.48, -0.345}},  // back_right
  {{-0.48, 0.345}},   // back_left
<<<<<<< HEAD
  {{0.48, -0.345}},   // front_right
  {{0.48, 0.345}},    // front_left
  {{-0.48, -0.345}},  // back_right
  {{-0.48, 0.345}},   // back_left
=======
  {{0.48, -0.345}},  // front_right
  {{0.48,  0.345}},  // front_left
  {{-0.48, -0.345}}, // back_right
  {{-0.48,  0.345}}, // back_left
>>>>>>> ec542ab (proxima_swerve_controller Piotrka z brancha swerve, przeniesiony do proxima_base)
}};

constexpr double pi = 3.14159265358979323846;

}  // namespace
<<<<<<< HEAD
}  // namespace
=======
}
>>>>>>> ec542ab (proxima_swerve_controller Piotrka z brancha swerve, przeniesiony do proxima_base)

controller_interface::CallbackReturn ProximaSwerveController::on_init()
{
  return controller_interface::CallbackReturn::SUCCESS;
}

<<<<<<< HEAD
controller_interface::CallbackReturn ProximaSwerveController::on_configure(
  const rclcpp_lifecycle::State &)
{
  cmd_vel_subscription_ = get_node()->create_subscription<geometry_msgs::msg::Twist>(
    "~/cmd_vel", rclcpp::QoS(10), [this](const geometry_msgs::msg::Twist::SharedPtr message) {
      cmd_vel_buffer_.writeFromNonRT(*message);
    });
=======
controller_interface::CallbackReturn
ProximaSwerveController::on_configure(
controller_interface::CallbackReturn ProximaSwerveController::on_configure(
  const rclcpp_lifecycle::State &)
{
  cmd_vel_subscription_ = get_node()->create_subscription<geometry_msgs::msg::Twist>(
    "~/cmd_vel", rclcpp::QoS(10), [this](const geometry_msgs::msg::Twist::SharedPtr message) {
      cmd_vel_buffer_.writeFromNonRT(*message);
    });
  cmd_vel_subscription_ =
    get_node()->create_subscription<geometry_msgs::msg::Twist>(
      "~/cmd_vel",
      rclcpp::QoS(10),
      [this](const geometry_msgs::msg::Twist::SharedPtr message)
      {
        cmd_vel_buffer_.writeFromNonRT(*message);
      });
>>>>>>> ec542ab (proxima_swerve_controller Piotrka z brancha swerve, przeniesiony do proxima_base)

  return controller_interface::CallbackReturn::SUCCESS;
}

<<<<<<< HEAD
controller_interface::CallbackReturn ProximaSwerveController::on_activate(
=======
controller_interface::CallbackReturn
ProximaSwerveController::on_activate(
>>>>>>> ec542ab (proxima_swerve_controller Piotrka z brancha swerve, przeniesiony do proxima_base)
controller_interface::CallbackReturn ProximaSwerveController::on_activate(
  const rclcpp_lifecycle::State &)
{
  for (auto & interface : command_interfaces_) {
    interface.set_value(0.0);
  }

  cmd_vel_buffer_.writeFromNonRT(geometry_msgs::msg::Twist());

  return controller_interface::CallbackReturn::SUCCESS;
}

<<<<<<< HEAD
controller_interface::CallbackReturn ProximaSwerveController::on_deactivate(
=======
controller_interface::CallbackReturn
ProximaSwerveController::on_deactivate(
>>>>>>> ec542ab (proxima_swerve_controller Piotrka z brancha swerve, przeniesiony do proxima_base)
controller_interface::CallbackReturn ProximaSwerveController::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
ProximaSwerveController::command_interface_configuration() const
{
  return {
    controller_interface::interface_configuration_type::INDIVIDUAL,
    {
      "front_right_swerve_joint/position",
      "front_left_swerve_joint/position",
      "back_right_swerve_joint/position",
      "back_left_swerve_joint/position",

      "front_right_wheel_joint/velocity",
      "front_left_wheel_joint/velocity",
      "back_right_wheel_joint/velocity",
      "back_left_wheel_joint/velocity",
<<<<<<< HEAD
    }};
=======
    }
  };
>>>>>>> ec542ab (proxima_swerve_controller Piotrka z brancha swerve, przeniesiony do proxima_base)
    }};
}

controller_interface::InterfaceConfiguration
ProximaSwerveController::state_interface_configuration() const
{
<<<<<<< HEAD
  return {controller_interface::interface_configuration_type::NONE, {}};
}

controller_interface::return_type ProximaSwerveController::update(
  const rclcpp::Time &, const rclcpp::Duration &)
=======
  return {
    controller_interface::interface_configuration_type::NONE,
    {}
  };
  return {controller_interface::interface_configuration_type::NONE, {}};
}

controller_interface::return_type ProximaSwerveController::update(
  const rclcpp::Time &, const rclcpp::Duration &)
  const rclcpp::Time &,
  const rclcpp::Duration &)
>>>>>>> ec542ab (proxima_swerve_controller Piotrka z brancha swerve, przeniesiony do proxima_base)
{
  const auto * command = cmd_vel_buffer_.readFromRT();
  if (command == nullptr) {
    return controller_interface::return_type::OK;
  }

  const double vx = command->linear.x;
  const double vy = command->linear.y;
  const double omega = command->angular.z;

  for (size_t i = 0; i < wheel_positions.size(); ++i) {
    const double wheel_x = wheel_positions[i][0];
    const double wheel_y = wheel_positions[i][1];

    const double wheel_vx = vx - omega * wheel_y;
    const double wheel_vy = vy + omega * wheel_x;

    const double linear_speed = std::hypot(wheel_vx, wheel_vy);
    double steering_angle = std::atan2(wheel_vy, wheel_vx);

    double wheel_angular_velocity = linear_speed / wheel_radius;

    // Skraca obrót do ±90°, przy czym kierunek koła zostaje odwrócony.
    if (steering_angle > pi / 2.0) {
      steering_angle -= pi;
      wheel_angular_velocity *= -1.0;
    } else if (steering_angle < -pi / 2.0) {
      steering_angle += pi;
      wheel_angular_velocity *= -1.0;
    }

    // Wtej kolejności są interfejsy w URDF i kontrolerze.
    command_interfaces_[i].set_value(steering_angle);
    command_interfaces_[i + 4].set_value(wheel_angular_velocity);
  }

  return controller_interface::return_type::OK;
}

}  // namespace proxima_swerve_controller

PLUGINLIB_EXPORT_CLASS(
  proxima_swerve_controller::ProximaSwerveController, controller_interface::ControllerInterface)

<<<<<<< HEAD
  proxima_swerve_controller::ProximaSwerveController, controller_interface::ControllerInterface)
=======
  proxima_swerve_controller::ProximaSwerveController,
  controller_interface::ControllerInterface)
>>>>>>> ec542ab (proxima_swerve_controller Piotrka z brancha swerve, przeniesiony do proxima_base)
