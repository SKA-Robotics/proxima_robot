# Testing proxima_swerve_controller

These files test the controller on the Proxima base, with mock hardware or with the MAB drives.

| Path | Contents |
|------|----------|
| [launch/swerve_controller_test.launch.py](launch/swerve_controller_test.launch.py) | Mock hardware by default (`use_mock_hardware:=false` for the drives with default CANdle settings). |
| [launch/swerve_controller_hardware_test.launch.py](launch/swerve_controller_hardware_test.launch.py) | The MAB drives through [proxima_swerve_hardware](../../proxima_swerve_hardware), with CANdle settings, RViz and an inactive start option. |
| [urdf/swerve_controller_test.urdf.xacro](urdf/swerve_controller_test.urdf.xacro) | Base geometry and the `<ros2_control>` block from `proxima_description`. |
| [config/swerve_controller_test_controllers.yaml](config/swerve_controller_test_controllers.yaml) | controller_manager, `joint_state_broadcaster` and the controller parameters. |

## Prerequisites for the drives

1. **USB access to the CANdle** (udev rule), see
   [proxima_swerve_hardware/testing/README.md](../../proxima_swerve_hardware/testing/README.md).
2. **All four modules** in `proxima_description/config/swerve_modules.yaml`. The controller needs
   the steering and wheel joints of every module, otherwise it does not activate.
3. **Steering zero and directions** in the drives: 0 rad = wheels straight ahead, a positive steering
   angle turns left and a positive wheel velocity drives forward (`steer_direction` /
   `drive_direction` in `swerve_modules.yaml`).

## Launching

```bash
# Without hardware
ros2 launch proxima_swerve_controller swerve_controller_test.launch.py

# Real drives
ros2 launch proxima_swerve_controller swerve_controller_hardware_test.launch.py
ros2 launch proxima_swerve_controller swerve_controller_hardware_test.launch.py activate_controller:=false
```

`swerve_controller_test.launch.py`:

| Argument            | Default | Description |
|---------------------|---------|-------------|
| `use_mock_hardware` | `true`  | `false`: the MAB drives, first CANdle found, 2M. |

`swerve_controller_hardware_test.launch.py`:

| Argument              | Default | Description |
|-----------------------|---------|-------------|
| `candle_serial`       | `209337924B31` | CANdle serial number (`candletool candle discover`). Empty: the first CANdle found. |
| `can_datarate`        | `2M`    | `1M`, `2M`, `5M` or `8M`. Must match the datarate configured in the drives. |
| `modules_file`        | `proxima_description/config/swerve_modules.yaml` | Modules and CAN IDs. |
| `activate_controller` | `true`  | `false`: the controller is loaded but inactive. Activate it with `ros2 control switch_controllers --activate proxima_swerve_controller`. |
| `rviz`                | `false` | Start RViz. |
| `gui`                 | `true`  | Start `rqt_robot_steering`. |

Both launch files start:
- `robot_state_publisher`;
- `ros2_control_node`;
- `joint_state_broadcaster`;
- `proxima_swerve_controller`, after `joint_state_broadcaster` is up;
- `rqt_robot_steering`, sending to `/proxima_swerve_controller/cmd_vel`.

On activation the controller first moves the steering to 0, then drives. On the drives, lift the
wheels off the ground for the first run. With `activate_controller:=false` you can check
`/joint_states` first.

**Driving without the GUI:** messages must be `TwistStamped`:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true \
  -r cmd_vel:=/proxima_swerve_controller/cmd_vel
```

**RViz:** set Fixed Frame to `odom` (the controller publishes `odom` → `base_link`), then Add → By
display type → RobotModel, with Description Topic `/robot_description`.
