import os

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def launch_setup(context):
    hw = LaunchConfiguration("hw").perform(context)
    device_id = int(LaunchConfiguration("device_id").perform(context))

    moveit_config = (
        MoveItConfigsBuilder("proxima", package_name="proxima_moveit_config")
        .robot_description(mappings={"ros2_control_hardware_type": hw})
        .to_moveit_configs()
    )

    servo_yaml_path = os.path.join(
        get_package_share_directory("proxima_moveit_config"), "config", "servo.yaml"
    )
    with open(servo_yaml_path, encoding="utf-8") as f:
        servo_params = yaml.safe_load(f)

    servo_node = Node(
        package="moveit_servo",
        executable="servo_node",
        name="servo_node",
        output="screen",
        parameters=[
            {"moveit_servo": servo_params},
            {"update_period": 0.01, "planning_group_name": "arm"},
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
        ],
    )

    joy_node = Node(
        package="joy",
        executable="joy_node",
        name="joy_node",
        output="screen",
        parameters=[{"device_id": device_id, "deadzone": 0.3, "autorepeat_rate": 20.0}],
    )

    joystick_control = Node(
        package="proxima_telop",
        executable="joystick_control",
        name="joystick_control",
        output="screen",
        parameters=[{
            "robot_joint_names": ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"],
            "base_frame_id": "root_link",
            "ee_frame_id": "tcp_connector",
            "twist_cmd_frame_id": "tcp_connector",
            "max_ev": [0.2, 0.2, 0.2, 0.7, 0.4, 0.4],
            "max_qd": [0.3, 0.3, 0.3, 0.6, 0.6, 1.0],
            "joy_topic": "/joy",
            "cartesian_command_in_topic": "/servo_node/delta_twist_cmds",
            "joint_command_in_topic": "/servo_node/delta_joint_cmds",
            "joint_topic": "/joint_states",
            "gripper_cmd_topic": "/grip_action_controller/gripper_cmd",
        }],
    )

    mode_switcher = Node(
        package="proxima_moveit_config",
        executable="servo_mode_switcher.py",
        name="servo_mode_switcher",
        output="screen",
    )

    nodes = [servo_node, joy_node, joystick_control]
    switcher_path = os.path.join(
        get_package_prefix("proxima_moveit_config"), "lib", "proxima_moveit_config", "servo_mode_switcher.py"
    )
    if os.path.exists(switcher_path):
        nodes.append(mode_switcher)
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "hw",
            default_value="mock_components",
            choices=["mock_components", "moteus", "real"],
            description="Musi być TO SAMO co w demo.launch.py",
        ),
        DeclareLaunchArgument("device_id", default_value="0", description="Numer pada (/dev/input/jsX)"),
        OpaqueFunction(function=launch_setup),
    ])
