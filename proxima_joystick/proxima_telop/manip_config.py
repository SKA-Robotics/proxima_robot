import numpy as np
from rclpy.node import Node


class ManipConfig:
    # Control params
    control_frequency: float = 30.0
    command_timeout: float = 0.3
    servo_gain: np.ndarray = np.array([20.0, 20.0, 20.0, 10.0, 10.0, 10.0])
    max_setpoint_position_distance: float = 0.05
    max_setpoint_orientation_distance: float = 0.12
    trajectory_duration: float = 6.0
    max_ev: np.ndarray = np.array(
        [0.2, 0.2, 0.2, 0.4, 0.4, 0.4]
    )  # Maximum cartesian velocity of the end effector
    max_qd: np.ndarray = np.array(
        [0.3, 0.3, 0.3, 0.6, 0.6, 1.0]
    )  # Maximum velocity of each of the arm joints
    max_drive_linear: float = 1.0
    max_drive_angular: float = 1.5

    # Robot params
    robot_joint_names: list[str] = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
    base_frame_id: str = 'base_link'
    ee_frame_id: str = 'link6'
    twist_cmd_frame_id: str = 'manip_camera_optical'

    # ROS params
    joy_topic: str = '/joy'
    cartesian_command_in_topic: str = '/manip/servo_node/delta_twist_cmds'
    joint_command_in_topic: str = '/manip/servo_node/delta_joint_cmds'
    pose_topic: str = '/pose_cmd'
    joint_topic: str = '/manip/joint_states'
    preset_request_topic: str = '/preset_request'
    mobile_base_cmd_topic: str = '/base/proxima_swerve_controller/cmd_vel'
    gripper_trajectory_topic: str = '/manip/grip_action_controller/follow_joint_trajectory'
    servo_command_type_service: str = '/manip/servo_node/switch_command_type'

    # Gripper: both fingers get the same position. URDF limits: -0.002 .. 0.0346,
    # a larger value moves the finger toward the center (closes)
    gripper_joint_names: list[str] = ['joint_gripper_left', 'joint_gripper_right']
    gripper_open_position: float = 0.0
    gripper_closed_position: float = 0.0346


DEFAULT_CONFIG = ManipConfig()


def _param(node: Node, name: str, default):
    """
    Declare a parameter on the node and return its value.

    A value passed at startup (launch file or ``--ros-args -p``) replaces
    *default*. Declaring twice is avoided so this can be called after the
    node already owns the parameter.
    """
    if node.has_parameter(name):
        return node.get_parameter(name).value
    return node.declare_parameter(name, default).value


def load_ros_params(node: Node) -> ManipConfig:
    """
    Load manipulator configuration from this node's ROS 2 parameters.

    Missing parameters keep the defaults from ``ManipConfig``. Pass the
    joystick node; Jazzy has no global parameter server.
    """
    config = ManipConfig()

    config.control_frequency = float(_param(node, 'control_frequency', config.control_frequency))
    config.command_timeout = float(_param(node, 'command_timeout', config.command_timeout))
    config.servo_gain = np.array(
        _param(node, 'servo_gain', config.servo_gain.tolist()), dtype=float
    )
    config.max_setpoint_position_distance = float(
        _param(node, 'max_setpoint_position_distance', config.max_setpoint_position_distance)
    )
    config.max_setpoint_orientation_distance = float(
        _param(node, 'max_setpoint_orientation_distance', config.max_setpoint_orientation_distance)
    )
    config.trajectory_duration = float(
        _param(node, 'trajectory_duration', config.trajectory_duration)
    )
    config.max_ev = np.array(_param(node, 'max_ev', config.max_ev.tolist()), dtype=float)
    config.max_qd = np.array(_param(node, 'max_qd', config.max_qd.tolist()), dtype=float)

    config.robot_joint_names = list(_param(node, 'robot_joint_names', config.robot_joint_names))
    config.base_frame_id = _param(node, 'base_frame_id', config.base_frame_id)
    config.ee_frame_id = _param(node, 'ee_frame_id', config.ee_frame_id)
    config.twist_cmd_frame_id = _param(node, 'twist_cmd_frame_id', config.twist_cmd_frame_id)

    config.joy_topic = _param(node, 'joy_topic', config.joy_topic)
    config.cartesian_command_in_topic = _param(
        node, 'cartesian_command_in_topic', config.cartesian_command_in_topic
    )
    config.pose_topic = _param(node, 'pose_topic', config.pose_topic)
    config.joint_command_in_topic = _param(
        node, 'joint_command_in_topic', config.joint_command_in_topic
    )
    config.gripper_trajectory_topic = _param(
        node, 'gripper_trajectory_topic', config.gripper_trajectory_topic
    )
    config.servo_command_type_service = _param(
        node, 'servo_command_type_service', config.servo_command_type_service
    )
    config.gripper_joint_names = list(
        _param(node, 'gripper_joint_names', config.gripper_joint_names)
    )
    config.gripper_open_position = float(
        _param(node, 'gripper_open_position', config.gripper_open_position)
    )
    config.gripper_closed_position = float(
        _param(node, 'gripper_closed_position', config.gripper_closed_position)
    )
    config.preset_request_topic = _param(node, 'preset_request_topic', config.preset_request_topic)
    config.max_drive_linear = _param(node, 'max_drive_linear', config.max_drive_linear)
    config.max_drive_angular = _param(node, 'max_drive_angular', config.max_drive_angular)
    config.mobile_base_cmd_topic = _param(
        node, 'mobile_base_cmd_topic', config.mobile_base_cmd_topic
    )

    return config
