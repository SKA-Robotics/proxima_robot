# proxima_swerve_controller

ros2_control controller (`proxima_swerve_controller/ProximaSwerveController`) for the Proxima
swerve base. It takes `geometry_msgs/TwistStamped` on `~/cmd_vel`, commands the steering
(position) and wheel (velocity) joints of the four modules, and publishes odometry on `~/odom`
and `/tf`.

Based on `swerve_drive_controller` by Nitin Maurya
([nitin2606/ros2_controllers](https://github.com/nitin2606/ros2_controllers/tree/feature/swerve-drive-controller/swerve_drive_controller),
Apache-2.0). Changes for Proxima:

- **Limited steering range.** The steering joints only turn from `steering_min_angle` to
  `steering_max_angle` (default -90° to 90°). A wheel at angle `a` driving forward moves the robot
  like a wheel at `a ± 180°` driving backward, so 180° of steering covers every direction. The
  controller picks the reachable angle closest to the measured one. If the wanted direction is past
  a limit by less than `steering_flip_tolerance`, the steering stays at the limit. Only further than
  that does the wheel turn over to the other side. This stops the wheels from flipping back and
  forth when driving sideways.
- **Wheel speed projection.** Wheel speed = wanted speed · cos(measured angle − wanted direction).
  A wheel that is still turning slows down, and never pushes the robot the wrong way.
- **Steering homing after activation.** The steering moves from where it is to 0 at
  `homing_velocity`. Until every steering joint is measured within `homing_tolerance` of 0, the
  wheels stay stopped and `cmd_vel` is ignored.
- **Deactivation** stops the wheels. The steering stays where it is.
- **Stop.** When stopped or on `cmd_vel` timeout, the wheels stop and keep their steering angle.

## File structure

| Path | Contents |
|------|----------|
| [src/proxima_swerve_controller.cpp](src/proxima_swerve_controller.cpp) | The controller: interfaces, homing, odometry, publishers. |
| [src/swerve_drive_kinematics.cpp](src/swerve_drive_kinematics.cpp) | Kinematics: wheel commands, steering limits, odometry. |
| [src/proxima_swerve_controller_parameters.yaml](src/proxima_swerve_controller_parameters.yaml) | All parameters with defaults and descriptions (generate_parameter_library). |
| [proxima_swerve_controller.xml](proxima_swerve_controller.xml) | Plugin description for pluginlib. |
| [testing](testing) | Launch files, URDF and controller config for testing the controller with mock hardware or the MAB drives. See [testing/README.md](testing/README.md). |
| [test](test) | `colcon test`: kinematics and controller unit tests. |

## Configuration

Example: [testing/config/swerve_controller_test_controllers.yaml](testing/config/swerve_controller_test_controllers.yaml).

| Parameter | Description |
|-----------|-------------|
| `front_left_wheel_joint`, … `rear_right_wheel_joint` | Wheel joints (velocity). `rear_*` are the `back_*` joints of Proxima. |
| `front_left_axle_joint`, … `rear_right_axle_joint` | Steering joints (position). |
| `wheelbase`, `trackwidth`, `wheel_radius` | Geometry in meters. Proxima: 0.96, 0.69, 0.12. |
| `steering_min_angle`, `steering_max_angle` | Steering range in rad. 0 is straight ahead and must be inside the range. |
| `steering_flip_tolerance` | How far (rad) past a limit the direction may go before the wheel turns over. |
| `homing_velocity`, `homing_tolerance`, `homing_timeout` | Steering homing after activation. |
| `cmd_vel_timeout` | Seconds without `cmd_vel` before the robot stops. |
| `base_footprint`, `odom`, `enable_odom_tf` | Odometry frames. Proxima: `base_link`, `odom`. |

The steering zero (wheels straight ahead) is set in the MD20 drive configuration, not here.

## Building

```bash
rosdep install --from-paths src/proxima_robot/proxima_base/proxima_swerve_controller --ignore-src -y
colcon build --packages-select proxima_description proxima_swerve_hardware proxima_swerve_controller
source install/setup.bash
```

## Launching

Both launch files start `ros2_control_node` with the Proxima base, `joint_state_broadcaster`, this
controller and `rqt_robot_steering` (sending to `/proxima_swerve_controller/cmd_vel`).
Arguments and prerequisites: [testing/README.md](testing/README.md).

```bash
# Mock hardware
ros2 launch proxima_swerve_controller swerve_controller_test.launch.py

# MAB drives through proxima_swerve_hardware
ros2 launch proxima_swerve_controller swerve_controller_hardware_test.launch.py
```

With real drives, lift the wheels off the ground for the first run.

## Testing

```bash
colcon test --packages-select proxima_swerve_controller
colcon test-result --verbose
```

## Troubleshooting

| Problem | Cause |
|---------|-------|
| Robot does not drive after activation, log says homing is not done | A steering joint does not reach 0 within `homing_tolerance` (drive disabled, wrong steering zero, tolerance too small). |
| `cmd_vel` has no effect | Messages must be `TwistStamped` (`rqt_robot_steering`: keep "stamped" checked; `teleop_twist_keyboard`: `-p stamped:=true`). Messages older than `cmd_vel_timeout` are ignored. |
| Activation fails with "Could not read the steering angle" | The hardware does not provide `<steering joint>/position` state. |
