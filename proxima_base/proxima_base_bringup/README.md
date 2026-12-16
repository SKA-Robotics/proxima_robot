# proxima_base_bringup

Launch file for the Proxima swerve base, with its own `controller_manager`. The counterpart of
[proxima_manip_bringup](../../proxima_manip/proxima_manip_bringup).

| Path | Contents |
|------|----------|
| [launch/proxima_base.launch.py](launch/proxima_base.launch.py) | `robot_state_publisher`, `ros2_control_node`, spawners, optional RViz. |
| [urdf/proxima_base.urdf.xacro](urdf/proxima_base.urdf.xacro) | Base geometry from `proxima_description` and the base `<ros2_control>` block only. |
| [config/proxima_base_controllers.yaml](config/proxima_base_controllers.yaml) | `/base/controller_manager`, `joint_state_broadcaster`, `proxima_swerve_controller`. |

## Namespace `/base`

The whole base runs in the `/base` namespace, with its own `controller_manager` and update loop.
Its description contains only the base `<ros2_control>` block, so the manager does not load the
manipulator hardware.

| What | Name |
|------|------|
| controller_manager | `/base/controller_manager` |
| robot description | `/base/robot_description` |
| joint states | `/base/joint_states` |
| velocity command (`TwistStamped`) | `/base/proxima_swerve_controller/cmd_vel` |
| odometry | `/base/proxima_swerve_controller/odom` |
| TF | global `/tf`, `/tf_static`; frames without prefix (`odom`, `base_link`, ...) |

- The keys in the controllers YAML are full node names (`/base/controller_manager`,
  `/base/proxima_swerve_controller`). A key without the namespace does not reach the node.
- `tf_frame_prefix: "/"` in the controller: an empty prefix would mean the controller namespace,
  that is `base/odom` and `base/base_link`.
- Pass the manager to `ros2 control`: `ros2 control list_controllers -c /base/controller_manager`.

## Launching

```bash
# Real drives (MAB through CANdle)
ros2 launch proxima_base_bringup proxima_base.launch.py

# Without hardware
ros2 launch proxima_base_bringup proxima_base.launch.py ros2_control_hardware_type:=mock_components

# Together with the manipulator (two terminals)
ros2 launch proxima_base_bringup proxima_base.launch.py ros2_control_hardware_type:=mock_components
ros2 launch proxima_manip_bringup proxima_manip.launch.py use_mock:=true
```

| Argument                     | Default | Description |
|------------------------------|---------|-------------|
| `ros2_control_hardware_type` | `real`  | `real`: MAB drives, `mock_components`: `mock_components/GenericSystem`. |
| `candle_serial`              | `209337924B31` | CANdle serial number (`candletool candle discover`). Empty: the first CANdle found. |
| `can_datarate`               | `2M`    | `1M`, `2M`, `5M` or `8M`. Must match the datarate configured in the drives. |
| `modules_file`               | `proxima_description/config/swerve_modules.yaml` | Modules and CAN IDs. The controller needs all four. |
| `activate_controller`        | `true`  | `false`: the controller is loaded but inactive. Activate it with `ros2 control switch_controllers -c /base/controller_manager --activate proxima_swerve_controller`. |
| `use_sim_time`               | `false` | Time from `/clock`. |
| `use_rviz`                   | `false` | Start RViz. |
| `publish_tf`                 | `true`  | `false`: `robot_state_publisher` publishes only `/base/robot_description`, no TF. [proxima_bringup](../../proxima_bringup) uses it, because it publishes the TF of the whole robot. |

`proxima_swerve_controller` starts after `joint_state_broadcaster`. On activation it first moves
the steering to 0, then drives according to `/base/proxima_swerve_controller/cmd_vel`. It publishes
the odometry and the `odom` → `base_link` TF.

The prerequisites for the drives (udev rule for the CANdle, steering zero and directions) are in
[proxima_swerve_controller/testing/README.md](../proxima_swerve_controller/testing/README.md).
