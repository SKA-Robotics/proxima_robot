# Testing proxima_swerve_hardware

These files test the hardware interface on its own, without the rest of the robot.

| Path | Contents |
|------|----------|
| [launch/swerve_test.launch.py](launch/swerve_test.launch.py) | Starts the test setup. |
| [urdf/swerve_test.urdf.xacro](urdf/swerve_test.urdf.xacro) | Base geometry and the `<ros2_control>` block. |
| [config/swerve_test_controllers.yaml](config/swerve_test_controllers.yaml) | controller_manager and the test controllers. |
| [gui/swerve_command_gui.py](gui/swerve_command_gui.py) | GUI with a slider for each joint. |

## Prerequisites

1. **candletool.** The `.deb` also installs the udev rule for the CANdle. Unplug the CANdle and plug
   it back in after installing.
   ```bash
   wget https://github.com/mabrobotics/CANdle-SDK/releases/download/v1.5.2/candletool-1.5.2-r-Linux-x86_64.deb
   echo "a69d25cdea4c89330017ba4e08e71551487ec543481291cf55c4ba08b48a9a73  candletool-1.5.2-r-Linux-x86_64.deb" | sha256sum -c
   sudo apt install ./candletool-1.5.2-r-Linux-x86_64.deb
   ```
2. **ROS packages.** Install them with `rosdep install --from-paths src --ignore-src -y`, or with
   apt: `sudo apt install ros-jazzy-ros2controlcli ros-jazzy-forward-command-controller`.
3. **Drive configuration.** Do this once per drive with candletool (`candletool md --help`):
   - Read the CAN IDs with `candletool md discover` and enter them in
     `proxima_description/config/swerve_modules.yaml`.
   - Set the datarate (default `2M`).
   - Set the gear ratio so that the drive reports radians at the output.
   - Set the steering zero with the wheel pointing straight: `candletool -d 2M md -i <ID> zero`,
     then `save`.
   - Set the limits and the CAN watchdog.

The CANdle talks to one process at a time, so don't run candletool while the launch file is running.

## Launching

```bash
# Without hardware
ros2 launch proxima_swerve_hardware swerve_test.launch.py use_mock_hardware:=true rviz:=true

# Real drives
ros2 launch proxima_swerve_hardware swerve_test.launch.py candle_serial:=<serial>
```

| Argument            | Default | Description |
|---------------------|---------|-------------|
| `use_mock_hardware` | `false` | `true`: `mock_components/GenericSystem` instead of the drives. |
| `candle_serial`     | `209337924B31` | CANdle serial number (`candletool candle discover`). Empty: the first CANdle found. |
| `can_datarate`      | `2M`    | `1M`, `2M`, `5M` or `8M`. Must match the datarate configured in the drives. |
| `modules_file`      | `proxima_description/config/swerve_modules.yaml` | Modules and CAN IDs. |
| `rviz`              | `false` | Start RViz. |
| `gui`               | `true`  | Start the slider GUI. Set it to `false` on a machine without a display, e.g. over SSH. |

The launch file starts:
- `robot_state_publisher`;
- `ros2_control_node`;
- `joint_state_broadcaster`, active;
- `steer_position_controller` and `wheel_velocity_controller` (`forward_command_controller`), loaded
  but inactive;
- the GUI;
- RViz, if `rviz:=true`.

Inactive controllers send nothing, so after startup the steering holds its position and the wheels
are stopped.

**Mock hardware** replaces the drives with ideal motors: the steering position equals the command
instantly, and the wheel position integrates the commanded velocity. It tests everything around the
plugin (URDF, launch file, controllers, GUI, `/joint_states`, TF), but not the plugin itself.

**RViz:** set Fixed Frame to `base_link`, then Add → By display type → RobotModel, with Description
Topic `/robot_description`.

## Sending commands

### GUI

The GUI has one section per controller and one slider per joint (rad or rad/s). It reads the joints
from `config/swerve_test_controllers.yaml`.

- A slider is enabled only when its controller is active and its joints appear in `/joint_states`.
- When a controller becomes active, the steering sliders take the measured positions and nothing is
  sent, so a drive that is not at zero stays where it is. The wheel sliders are set to 0, and 0 is
  sent.
- **Aktywuj** / **Dezaktywuj** activates or deactivates the controller. Before deactivating, the
  wheel controller sends 0, because the hardware interface keeps the last command.
- **Synchronizuj z odczytem** (steering) sets the sliders to the measured positions.
- **STOP (0)** (wheels) sets all speeds to 0.
- Closing the window stops the wheels.
- Slider ranges come from the joint limits in the URDF. Wheels have no limit, so they use
  `±default_velocity_limit`.

To run the GUI without the launch file, use `ros2 run proxima_swerve_hardware swerve_command_gui`.

| Parameter                | Default | Description |
|--------------------------|---------|-------------|
| `controllers_file`       | `config/swerve_test_controllers.yaml` | Where the joint lists are read from. |
| `controllers`            | `[steer_position_controller, wheel_velocity_controller]` | Controllers shown in the GUI. |
| `default_velocity_limit` | `5.0`   | Wheel slider range [rad/s]. |
| `publish_rate`           | `20.0`  | How often changed commands are sent [Hz]. |

### Command line

```bash
ros2 control switch_controllers --activate steer_position_controller wheel_velocity_controller
ros2 topic echo --once /joint_states
ros2 topic pub --once /steer_position_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.2, 0.0, 0.0, 0.0]}"
ros2 topic pub --once /wheel_velocity_controller/commands std_msgs/msg/Float64MultiArray "{data: [1.0, 0.0, 0.0, 0.0]}"
ros2 topic pub --once /wheel_velocity_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.0]}"
ros2 control switch_controllers --deactivate steer_position_controller wheel_velocity_controller
```

Each message has one value per joint, in the order of `joints` in
`config/swerve_test_controllers.yaml`. A steering message sets **every** steering joint, so for
modules that should not move, put their current positions from `/joint_states`. Stop the wheels
before deactivating the controller.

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

## Troubleshooting

| Symptom | Cause / fix |
|---------|-------------|
| `CANdle not found on USB` | Check the cable and the udev rule. Check that `candle_serial` is right and that candletool is not running. Run `candletool candle discover`. |
| `MD id X (...) does not respond` | Possible causes: wrong ID in `swerve_modules.yaml`, the drive's datarate differs from `can_datarate`, no power, or CAN termination. Run `candletool -d 2M md discover`. |
| `ros2_control_node` exits with `Failed to set the initial state` | The hardware did not start; the cause is in the log line above. To keep the node running while you debug, uncomment `shutdown_on_initial_state_failure: false` in `config/swerve_test_controllers.yaml`. |
| `read failed N cycles in a row` | Communication was lost and the drives were disabled. |
| `Loader for controller ... not found`, `ros2: invalid choice: 'control'` | Install the ROS packages from [Prerequisites](#prerequisites). |
| `qt.qpa.xcb: could not connect to display` | No display: launch with `gui:=false`. |
| GUI sliders greyed out | The controller is inactive, or `/joint_states` or `/robot_description` is missing. The status bar shows which. |
| RViz shows `No transform` for some links | The module is not in `swerve_modules.yaml`, so its joints have no state. |
| Steering or wheel turns the wrong way | Set `steer_direction: -1` or `drive_direction: -1` in `swerve_modules.yaml`. |
| Values in the wrong units | Fix the gear ratio in the drive configuration (candletool). |
| `Could not enable FIFO RT scheduling policy` | Harmless during tests. |
