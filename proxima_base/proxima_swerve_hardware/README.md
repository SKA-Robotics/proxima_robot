# proxima_swerve_hardware

ros2_control hardware interface (`proxima_swerve_hardware/MabSystem`) for the MAB Robotics drives
of the Proxima swerve base. All drives are on one CAN FD bus behind a single CANdle (USB).

Each swerve module has two drives:

| Joint                   | Drive           | Command interface  | State interfaces       |
|-------------------------|-----------------|--------------------|------------------------|
| `<module>_swerve_joint` | MD20 (steering) | `position` [rad]   | `position`, `velocity` |
| `<module>_wheel_joint`  | MD80 (wheel)    | `velocity` [rad/s] | `position`, `velocity` |

`<module>` is `front_left`, `front_right`, `back_left` or `back_right`. The plugin drives one
motor per joint in `<ros2_control>`. Which modules are included is set in
`proxima_description/config/swerve_modules.yaml`.

## File structure

| Path | Contents |
|------|----------|
| [src](src), [include](include) | The `MabSystem` plugin. |
| [proxima_swerve_hardware.xml](proxima_swerve_hardware.xml) | Plugin description for pluginlib. |
| [testing](testing) | Launch file, URDF, controller config and slider GUI for testing the hardware interface on its own. See [testing/README.md](testing/README.md). |
| [test](test) | `colcon test`: checks the generated `<ros2_control>` block. |
| [udev](udev) | udev rule giving non-root users USB access to the CANdle. |

The robot-specific files are in `proxima_description`:

| Path | Contents |
|------|----------|
| `config/swerve_modules.yaml` | Modules and CAN IDs of their drives. This is the only place where CAN IDs are set. |
| `urdf/mobile_bases/proxima_base.ros2_control.xacro` | The `proxima_base_ros2_control` macro, which generates the `<ros2_control>` block. |

## Configuration

### Drives: `swerve_modules.yaml`

```yaml
front_left:
  steer_can_id: 318      # MD20 -> front_left_swerve_joint
  drive_can_id: 566      # MD80 -> front_left_wheel_joint
  # steer_direction: -1  # optional: reverses the drive direction (default 1)
  # drive_direction: -1
```

Modules not listed in the file are left out of `<ros2_control>`. To find the CAN IDs, run
`candletool md discover`.

### Macro arguments: `proxima_base_ros2_control`

| Argument            | Description |
|---------------------|-------------|
| `name`              | Name of the ros2_control component. |
| `use_mock_hardware` | `true`: `mock_components/GenericSystem` instead of the drives. |
| `modules`           | Contents of `swerve_modules.yaml`, loaded with `xacro.load_yaml`. |
| `candle_serial`     | CANdle serial number (`candletool candle discover`). Empty: the first CANdle found. |
| `can_datarate`      | `1M`, `2M`, `5M` or `8M`. Must match the datarate configured in the drives. |

Gear ratio, steering zero, limits and the CAN watchdog are not set in this package. They are part
of each drive's own configuration (candletool). The drives report radians at the output.

## Behaviour

- **Configure:** connects to the CANdle and checks that every drive responds. The drives stay
  disabled.
- **Activate:** before the drives are enabled, the steering command is set to the measured position
  and the wheel command is set to 0, so nothing moves until a controller sends a command.
- **Each cycle:** `read()` and `write()` send one CAN frame per drive each. The command is sent every
  cycle, which keeps the drive watchdog fed. A command that was never set (NaN) is not sent.
- **Communication loss:** after 10 consecutive cycles without a response, the plugin returns
  `ERROR`.
- **Deactivate, shutdown, error:** the wheels get 0 rad/s, then all drives are disabled.
- The plugin never zeroes the encoders.

## Building

```bash
rosdep install --from-paths src/proxima_robot/proxima_base/proxima_swerve_hardware --ignore-src -y
colcon build --packages-select proxima_description proxima_swerve_hardware
source install/setup.bash
```

The build downloads CANdle-SDK v1.5.2 with CMake FetchContent, so the first build needs internet
access. To build offline from a local clone of the SDK:

```bash
colcon build --packages-select proxima_swerve_hardware \
  --cmake-args -DFETCHCONTENT_SOURCE_DIR_CANDLESDK=/path/to/CANdle-SDK
```

USB access to the CANdle requires the udev rule [udev/99-candle.rules](udev/99-candle.rules).
candletool is not needed, but if it is installed, its `.deb` has already added the same rule. To
install the rule, see [testing/README.md](testing/README.md).

## Using it in a robot description

See [testing/urdf/swerve_test.urdf.xacro](testing/urdf/swerve_test.urdf.xacro).

## Testing

To launch the test setup, see [testing/README.md](testing/README.md). To run the automated tests:

```bash
colcon test --packages-select proxima_swerve_hardware
colcon test-result --verbose
```
