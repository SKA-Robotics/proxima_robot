# proxima_swerve_controller

ros2_control controller (`proxima_swerve_controller/ProximaSwerveController`) for the Proxima
swerve base. The base has four modules. Each module has a steering joint (MD20, position command)
and a wheel joint (MD80, velocity command). The controller turns a robot velocity
(`TwistStamped` on `~/cmd_vel`) into steering angles and wheel velocities. It ramps the robot
velocity, keeps the steering inside its 180° range and publishes odometry.

Based on `swerve_drive_controller` by Nitin Maurya
([nitin2606/ros2_controllers](https://github.com/nitin2606/ros2_controllers/tree/feature/swerve-drive-controller/swerve_drive_controller),
Apache-2.0). Added for Proxima: limited steering range, wheel speed projection, steering homing,
velocity ramp, steering speed limit.

## What it does

Every control cycle (100 Hz in the test config) the controller:

1. reads the measured angle of every steering joint (`<steering joint>/position` state);
2. moves its velocity command towards `cmd_vel`, within the `linear.*` and `angular.*` limits. All
   three axes cover the same fraction of the way, so during the ramp the robot keeps the commanded
   direction and turn radius. Limiting each axis on its own would change the path and turn the
   steering for nothing;
3. computes the direction and speed every wheel should move at, from that velocity;
4. picks a steering angle the joint can reach. A wheel at angle *a* driving forward moves the robot
   like a wheel at *a* ± 180° driving backward, so 180° of steering covers every direction. Of these
   angles, it takes the one inside the limits that is closest to the measured angle. The limits are
   `steering_min_angle` and `steering_max_angle`, widened by `steering_flip_tolerance`. The result
   is clamped to the limits;
5. sets the wheel velocity to *wanted speed* · cos(*measured angle* − *wanted direction*) /
   `wheel_radius`. A wheel that is still turning slows down and never pushes the robot the wrong way;
6. if any steering joint is further than `steering_alignment_tolerance` from its target, does not
   speed up: the robot brakes along its current path (`max_deceleration`) while the steering turns.
   From standstill the wheels wait. This ends when every steering joint is within
   `steering_resume_tolerance`. The gap between the two stops the braking from switching on and off
   all the time;
7. if any wheel is faster than its `*_velocity_threshold`, slows all wheels down by the same factor;
8. moves every steering command towards its new angle at most at `steering_max_velocity`;
9. writes the commands and updates the odometry from the measured wheel velocities and steering
   angles.

| Situation | Steering | Wheels |
|-----------|----------|--------|
| After activation (homing) | Moves from where it is to 0 at `homing_velocity` | 0. `cmd_vel` is ignored until every steering joint is within `homing_tolerance` of 0 |
| Driving | Angle from step 4, approached at `steering_max_velocity` | Velocity from steps 5–7 |
| A steering joint further than `steering_alignment_tolerance` from its target | Turns to the target | From standstill: 0. While driving: the robot brakes, every wheel with its projected speed |
| Wanted direction past a limit by less than `steering_flip_tolerance` (e.g. driving sideways with a bit of noise) | Stays at the limit | Almost full speed |
| Wanted direction further past a limit | Turns over to the other side (up to 180° of travel) | The robot brakes (`steering_alignment_tolerance`). Without it: slow down, stop at 90° of error, then turn the other way |
| Stop, or a wheel slower than `min_wheel_speed` | Keeps its angle | 0, after braking with the ramp |
| No new `cmd_vel` for `cmd_vel_timeout` | Keeps its angle | Brake to 0 at `max_deceleration` |
| Deactivation | Keeps its last target | 0 |

The ramp and steering limits are off by default. Then a new velocity and a new steering angle
(also a 180° turn-over) are sent at once, and the drives move as fast as their own configuration
allows. The Proxima config sets them (see Configuration).

## Interfaces

| Kind | Name | Type / unit |
|------|------|-------------|
| Subscribed topic | `~/cmd_vel` | `geometry_msgs/msg/TwistStamped`. A zero stamp is replaced by the time of arrival. |
| Published topic | `~/odom` | `nav_msgs/msg/Odometry`, frame `odom`, child frame `base_footprint` (parameters) |
| Published topic | `/tf` | `odom` → `base_footprint`, if `enable_odom_tf` |
| Command interfaces | `<wheel joint>/velocity`, `<steering joint>/position` | rad/s, rad |
| State interfaces | `<wheel joint>/velocity`, `<steering joint>/position` | rad/s, rad |
| Reference interfaces (chaining) | `proxima_swerve_controller/linear/x`, `/linear/y`, `/angular/z` | m/s, rad/s |

With the controller named `proxima_swerve_controller` (as in the test config), `~/` is
`/proxima_swerve_controller/`.

## File structure

| Path | Contents |
|------|----------|
| [src/proxima_swerve_controller.cpp](src/proxima_swerve_controller.cpp) | The controller: interfaces, homing, odometry, publishers. |
| [src/swerve_drive_kinematics.cpp](src/swerve_drive_kinematics.cpp) | Kinematics: wheel commands, steering limits, odometry. |
| [src/twist_limiter.cpp](src/twist_limiter.cpp) | Robot velocity ramp (`TwistLimiter`). |
| [src/proxima_swerve_controller_parameters.yaml](src/proxima_swerve_controller_parameters.yaml) | All parameters with defaults and descriptions (generate_parameter_library). |
| [include/proxima_swerve_controller/custom_validators.hpp](include/proxima_swerve_controller/custom_validators.hpp) | Parameter check for limits: greater than 0, or NaN (no limit). |
| [proxima_swerve_controller.xml](proxima_swerve_controller.xml) | Plugin description for pluginlib. |
| [testing](testing) | Launch files, URDF and controller config for testing with mock hardware or the MAB drives. See [testing/README.md](testing/README.md). |
| [test](test) | `colcon test`: kinematics, ramp and controller unit tests. |

## Configuration

Parameters go under `proxima_swerve_controller: ros__parameters:` in the controller config,
as in [testing/config/swerve_controller_test_controllers.yaml](testing/config/swerve_controller_test_controllers.yaml)
(the "Proxima" column). All parameters are read once, when the controller is loaded.

| Parameter | Default | Proxima | Description |
|-----------|---------|---------|-------------|
| `front_left_wheel_joint`, `front_right_wheel_joint`, `rear_left_wheel_joint`, `rear_right_wheel_joint` | `""` | `<module>_wheel_joint` | Wheel joints. `rear_*` are the `back_*` joints. |
| `front_left_axle_joint`, `front_right_axle_joint`, `rear_left_axle_joint`, `rear_right_axle_joint` | `""` | `<module>_swerve_joint` | Steering joints. |
| `wheelbase` | 0.85 | 0.96 | Distance between front and rear wheels (m). |
| `trackwidth` | 0.75 | 0.69 | Distance between left and right wheels (m). |
| `offset` | [0, 0] | [0, 0] | Offset of the base frame from the center of the wheels (m). |
| `wheel_radius` | 0.04 | 0.12 | m |
| `steering_min_angle`, `steering_max_angle` | −π/2, π/2 | −π/2, π/2 | Steering range (rad). 0 is straight ahead and must be inside. |
| `steering_flip_tolerance` | 0.1745 (10°) | 0.1745 | How far past a limit the wanted direction may go before the wheel turns over. |
| `min_wheel_speed` | 0.001 | 0.001 | m/s. Slower wheels stop and keep their angle. |
| `steering_max_velocity` | NaN | 2.0 | rad/s. Max speed of the steering command while driving. |
| `steering_alignment_tolerance` | NaN | 0.26 (15°) | rad. Further from its target, the robot brakes (from standstill: waits). |
| `steering_resume_tolerance` | NaN | 0.17 (10°) | rad. The braking ends this close to the target. Not larger than `steering_alignment_tolerance`. NaN: the same value. |
| `homing_velocity` | 0.5 | 0.5 | rad/s, steering speed during homing. |
| `homing_tolerance` | 0.02 | 0.02 | rad. Homing ends when every steering joint is this close to 0. |
| `homing_timeout` | 10.0 | 10.0 | s. After this, an unfinished homing is logged as an error every 2 s. The wheels stay stopped. |
| `front_left_velocity_threshold`, … `rear_right_velocity_threshold` | 2.0 | 2.0 | Max wheel speed (m/s). If one wheel is faster, all slow down by the same factor. |
| `linear.max_velocity` | NaN | 0.5 | m/s, of (`linear.x`, `linear.y`). A faster command is scaled down as a whole, `angular.z` too. |
| `linear.max_acceleration`, `linear.max_deceleration` | NaN | 0.5, 1.0 | m/s². Deceleration: also after a `cmd_vel` timeout. NaN: same as acceleration. |
| `angular.max_velocity` | NaN | 1.0 | rad/s. A faster command is scaled down as a whole. |
| `angular.max_acceleration`, `angular.max_deceleration` | NaN | 1.0, 2.0 | rad/s². |
| `cmd_vel_timeout` | 0.5 | 0.5 | s without a new `cmd_vel` before the robot brakes to a stop. |
| `odom`, `base_footprint` | `odom`, `base_footprint` | `odom`, `base_link` | Odometry frames. |
| `tf_frame_prefix` | `""` | `""` | Prefix for both frames. Empty: the controller's namespace. |
| `enable_odom_tf` | true | true | Publish `odom` → `base_footprint` on `/tf`. |
| `open_loop` | false | false | true: odometry from the commands instead of the measured states. |
| `pose_covariance_diagonal`, `twist_covariance_diagonal` | zeros | zeros | Diagonals of the odometry covariances. |

NaN means no limit. The ramp moves all three axes by the same fraction of the way, so the tightest
limit sets the pace. While the robot drives at speed *v*, the ramp turns the wheel direction at up to
about *a* / *v*, where *a* is the larger of `linear.max_acceleration` and `linear.max_deceleration`.
Keep `steering_max_velocity` near this for the usual speeds, then the robot only brakes for large
steering moves, such as a turn-over at a limit.

### What the drives must provide

The controller trusts the measured angles and the configured range. It cannot check them. Before
the first run, make sure that:

- **steering 0 rad = wheel straight ahead** (along +x of the robot), after every power-up;
- **a positive steering angle turns the wheel left** (counterclockwise seen from above);
- **a positive wheel velocity rolls the wheel forward** when its steering is at 0;
- **`steering_min_angle` / `steering_max_angle` are inside the mechanical range** of every module.
  The controller can send exactly these angles and hold them, e.g. when driving sideways.

The zero and the limits are part of each drive's configuration (candletool). The directions are set
with `steer_direction` / `drive_direction` in `proxima_description/config/swerve_modules.yaml`.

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

Driving without the GUI:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true \
  -r cmd_vel:=/proxima_swerve_controller/cmd_vel
```

## Testing

```bash
colcon test --packages-select proxima_swerve_controller
colcon test-result --verbose
```

## Troubleshooting

| Problem | Cause |
|---------|-------|
| Activation fails, interfaces not found | A module is missing in `swerve_modules.yaml`. The controller needs all four. |
| Activation fails with "Could not read the steering angle" | The hardware does not provide `<steering joint>/position` state. |
| Robot does not drive after activation, homing error in the log | A steering joint does not get within `homing_tolerance` of 0: drive disabled, wrong zero, or the drive's position error is larger than the tolerance. |
| `cmd_vel` has no effect | Messages must be `TwistStamped` (rqt_robot_steering: keep "stamped" checked). Messages older than `cmd_vel_timeout` are ignored, and so is everything during homing. |
| Robot keeps driving after the sender stops | `cmd_vel` stamped by a computer whose clock is ahead: the message stays fresh until the robot's clock catches up. Synchronize the clocks or send zero stamps. |
| Warning "Steering range … is narrower than 180 degrees" | Some directions can only be reached approximately (up to the missing angle). |
| Wheels turn over back and forth when driving sideways | The command keeps crossing 90° by more than `steering_flip_tolerance`. Increase it. |
| Steering jerks on direction changes | `steering_max_velocity` not set: steering angles are sent as steps. |
| Robot brakes for a moment when changing direction | A steering joint is further than `steering_alignment_tolerance` from its target: a turn-over at a steering limit, or `steering_max_velocity` too low for the ramp (see Configuration). |
| Wheels do not start, log "The wheels have been waiting … for the steering" | A steering joint does not get within `steering_resume_tolerance` of its target: the drive does not follow, wrong zero, or a target outside its mechanical range. |
| Odometry drifts or goes the wrong way | Wrong `drive_direction` / `steer_direction`, `wheel_radius` or geometry. |
