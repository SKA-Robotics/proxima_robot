# proxima_bringup

Launch file for the Proxima robot: the base, the manipulator or both, and one description of the
running robot.

| Path | Contents |
|------|----------|
| [launch/proxima_bringup.launch.py](launch/proxima_bringup.launch.py) | Includes the base and/or manipulator bringup (`configuration`), starts the top-level `robot_state_publisher` and `joint_state_publisher`. |

## What runs

| Part | Namespace | Contents |
|------|-----------|----------|
| [proxima_base_bringup](../proxima_base/proxima_base_bringup) | `/base` | `controller_manager`, swerve controller, `/base/robot_description` |
| [proxima_manip_bringup](../proxima_manip/proxima_manip_bringup) | `/manip` | `controller_manager`, arm and gripper controllers, `move_group`, `/manip/robot_description` |
| `joint_state_publisher` | `/` | merges `/base/joint_states` and/or `/manip/joint_states` (the running parts) into `/joint_states` |
| `robot_state_publisher` | `/` | full robot on `/robot_description` and its TF |

## Three robot descriptions

All three are generated from the same xacro files in `proxima_description`, so the joint names
always match:

| Topic | Contents | Used by |
|-------|----------|---------|
| `/robot_description` | the running parts (`configuration`): base + manipulator on its mount, base only or manipulator only; no `<ros2_control>` | TF, RViz, `joint_state_publisher` |
| `/base/robot_description` | base + the base `<ros2_control>` block | `/base/controller_manager` |
| `/manip/robot_description` | manipulator + the arm `<ros2_control>` blocks | `/manip/controller_manager`, MoveIt |

A `controller_manager` loads every `<ros2_control>` block in its description. With the full
description both managers would load both hardware sets, and two processes would open the same
CAN devices. That is why each manager keeps its own description.

The bringups are started with `publish_tf:=false`: their `robot_state_publisher` publishes only the
description for the `controller_manager`, without TF. Otherwise each transform would be published
twice. The TF of the whole robot comes from the full `robot_state_publisher`, and `odom` →
`base_link` from the swerve controller.

MoveIt still uses the manipulator-only description (`/manip/robot_description`), so it does not
check collisions between the arm and the base.

## Launching

```bash
# Real hardware
ros2 launch proxima_bringup proxima_bringup.launch.py

# Without hardware
ros2 launch proxima_bringup proxima_bringup.launch.py use_mock:=true

# Only the base or only the manipulator
ros2 launch proxima_bringup proxima_bringup.launch.py configuration:=base
ros2 launch proxima_bringup proxima_bringup.launch.py configuration:=manip
```

| Argument                   | Default | Description |
|----------------------------|---------|-------------|
| `configuration`            | `all`   | `all`, `base` or `manip`: which bringups run. |
| `use_mock`                 | `false` | `true`: `mock_components/GenericSystem` instead of the motors. |
| `use_sim_time`             | `false` | Time from `/clock`. |

Driving the base: `TwistStamped` on `/base/proxima_swerve_controller/cmd_vel`. The gamepad
(`ros2 launch proxima_telop telop.launch.py`, drive mode) publishes there. Without a new command for
0.5 s (`cmd_vel_timeout`) the base brakes. The arm: see
[proxima_manip](../proxima_manip/README.md) (topics under `/manip/`).
