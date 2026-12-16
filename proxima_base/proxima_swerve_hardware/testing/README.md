# Testing proxima_swerve_hardware

These files test the hardware interface on its own, without the rest of the robot.

| Path | Contents |
|------|----------|
| [launch/swerve_test.launch.py](launch/swerve_test.launch.py) | Starts the test setup. |
| [urdf/swerve_test.urdf.xacro](urdf/swerve_test.urdf.xacro) | Base geometry and the `<ros2_control>` block. |
| [config/swerve_test_controllers.yaml](config/swerve_test_controllers.yaml) | controller_manager and the test controllers. |
| [gui/swerve_command_gui.py](gui/swerve_command_gui.py) | GUI with a slider for each joint. |

## Prerequisites

1. **ROS packages.** Install them with `rosdep install --from-paths src --ignore-src -y`, or with
   apt: `sudo apt install ros-jazzy-ros2controlcli ros-jazzy-forward-command-controller`.
2. **USB access to the CANdle** (udev rule). Skip this if candletool is installed
   ```bash
   sudo cp src/proxima_robot/proxima_base/proxima_swerve_hardware/udev/99-candle.rules /etc/udev/rules.d/
   sudo udevadm control --reload-rules && sudo udevadm trigger
   ```

## Launching

```bash
# Without hardware
ros2 launch proxima_swerve_hardware swerve_test.launch.py use_mock_hardware:=true rviz:=true

# Real drives
ros2 launch proxima_swerve_hardware swerve_test.launch.py
```

| Argument            | Default | Description |
|---------------------|---------|-------------|
| `use_mock_hardware` | `false` | `true`: `mock_components/GenericSystem` instead of the drives. |
| `candle_serial`     | `209337924B31` | CANdle serial number (`candletool candle discover`). Empty: the first CANdle found. |
| `can_datarate`      | `2M`    | `1M`, `2M`, `5M` or `8M`. Must match the datarate configured in the drives. |
| `modules_file`      | `proxima_description/config/swerve_modules.yaml` | Modules and CAN IDs. |
| `rviz`              | `false` | Start RViz. |
| `gui`               | `true`  | Start the slider GUI. |

The launch file starts:
- `robot_state_publisher`;
- `ros2_control_node`;
- `joint_state_broadcaster`, active;
- `steer_position_controller` and `wheel_velocity_controller` (`forward_command_controller`), loaded
  but inactive (you activate them through GUI);
- the GUI;
- RViz, if `rviz:=true`.

**Mock hardware** replaces the drives with ideal motors: the steering position equals the command
instantly, and the wheel position integrates the commanded velocity. It tests everything around the
plugin (URDF, launch file, controllers, GUI, `/joint_states`, TF), but not the plugin itself.

**RViz:** set Fixed Frame to `base_link`, then Add → By display type → RobotModel, with Description
Topic `/robot_description`.

## Changing the tested modules

1. In `proxima_description/config/swerve_modules.yaml`, list the drives the hardware interface should
   control.
2. In `config/swerve_test_controllers.yaml`, list the `joints` the controllers command. They must be
   joints of modules from step 1.

The GUI picks up the change on its own.

## Automated tests

```bash
colcon test --packages-select proxima_swerve_hardware
colcon test-result --verbose
```

The tests check the generated `<ros2_control>` block, for both real and mock hardware:
- every joint exists in the URDF;
- the interfaces are correct;
- the CAN IDs are unique.
