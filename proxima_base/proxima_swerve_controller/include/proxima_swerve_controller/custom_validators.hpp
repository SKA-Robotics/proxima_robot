// Parameter validators for generate_parameter_library that are not in rsl.

#ifndef PROXIMA_SWERVE_CONTROLLER__CUSTOM_VALIDATORS_HPP_
#define PROXIMA_SWERVE_CONTROLLER__CUSTOM_VALIDATORS_HPP_

#include <cmath>
#include <rclcpp/parameter.hpp>
#include <rsl/parameter_validators.hpp>
#include <string>
#include <tl/expected.hpp>

namespace proxima_swerve_controller
{

/// Like rsl::gt, but NaN is accepted too. NaN means "no limit".
template <typename T>
tl::expected<void, std::string> gt_or_nan(rclcpp::Parameter const & parameter, T expected_value)
{
  if (std::isnan(parameter.as_double())) {
    return {};
  }
  return rsl::gt<T>(parameter, expected_value);
}

}  // namespace proxima_swerve_controller

#endif  // PROXIMA_SWERVE_CONTROLLER__CUSTOM_VALIDATORS_HPP_
