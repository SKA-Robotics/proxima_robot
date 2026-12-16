# proxima_robot

ROS 2 (Jazzy) packages for the Proxima rover.

## Packages

Each package and each group directory has its own `README.md` with details.

| Package | Description |
|---------|-------------|
| [proxima_bringup](proxima_bringup) | Launch file for the whole robot: base (`/base`), manipulator (`/manip`) and the full robot description. |
| [proxima_description](proxima_description) | URDF/Xacro model of the rover, meshes and physical parameters. |
| [proxima_manip_hardware](proxima_manip/proxima_manip_hardware) | ros2_control hardware interfaces for the manipulator (moteus, Dynamixel). |
| [proxima_moveit_config](proxima_manip/proxima_moveit_config) | MoveIt configuration for the manipulator. |
| [proxima_base_bringup](proxima_base/proxima_base_bringup) | Launch file for the swerve base, with its own controller_manager. |
| [proxima_swerve_controller](proxima_base/proxima_swerve_controller) | ros2_control controller for the swerve drive. |
| [proxima_swerve_hardware](proxima_base/proxima_swerve_hardware) | ros2_control hardware interfaces for the mobile base (MAB Robotics). |
| [proxima_navigation](proxima_navigation) | Nav2 configuration. |
| [proxima_sim_gazebo](proxima_sim/proxima_sim_gazebo) | Gazebo simulation of the rover. |
| [proxima_joystick](proxima_joystick) | Gamepad teleoperation. |

## Building

Clone the repository into the `src/` directory of a colcon workspace:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

## Testing

```bash
colcon test
colcon test-result --verbose
```

CI (`.github/workflows/ci.yml`) builds and tests all packages in the `ros:jazzy` container.
