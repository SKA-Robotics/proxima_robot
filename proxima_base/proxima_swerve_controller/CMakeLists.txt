cmake_minimum_required(VERSION 3.16)
project(proxima_swerve_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(THIS_PACKAGE_INCLUDE_DEPENDS
  angles
  controller_interface
  generate_parameter_library
  geometry_msgs
  hardware_interface
  lifecycle_msgs
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  tf2
  tf2_geometry_msgs
  tf2_msgs
)

find_package(ament_cmake REQUIRED)
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

# Generuje proxima_swerve_controller/proxima_swerve_controller_parameters.hpp (Params, ParamListener)
# custom_validators.hpp: walidator gt_or_nan (NaN = brak limitu).
generate_parameter_library(proxima_swerve_controller_parameters
  src/proxima_swerve_controller_parameters.yaml
  include/proxima_swerve_controller/custom_validators.hpp
)

add_library(${PROJECT_NAME} SHARED
  src/proxima_swerve_controller.cpp
  src/swerve_drive_kinematics.cpp
  src/twist_limiter.cpp
)

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

target_link_libraries(${PROJECT_NAME} PUBLIC
  proxima_swerve_controller_parameters
  angles::angles
  controller_interface::controller_interface
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  realtime_tools::realtime_tools
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
  ${geometry_msgs_TARGETS}
  ${lifecycle_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${tf2_msgs_TARGETS}
)

pluginlib_export_plugin_description_file(
  controller_interface
  proxima_swerve_controller.xml
)

if(BUILD_TESTING)
  find_package(ament_cmake_gmock REQUIRED)

  ament_add_gmock(test_swerve_drive_kinematics test/test_swerve_drive_kinematics.cpp)
  target_link_libraries(test_swerve_drive_kinematics ${PROJECT_NAME})

  ament_add_gmock(test_twist_limiter test/test_twist_limiter.cpp)
  target_link_libraries(test_twist_limiter ${PROJECT_NAME})

  ament_add_gmock(test_proxima_swerve_controller test/test_proxima_swerve_controller.cpp)
  target_link_libraries(test_proxima_swerve_controller ${PROJECT_NAME})
endif()

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(
  DIRECTORY testing
  DESTINATION share/${PROJECT_NAME}
)

install(TARGETS ${PROJECT_NAME} proxima_swerve_controller_parameters
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})
ament_package()
