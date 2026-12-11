import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    use_mock_hardware = LaunchConfiguration('use_mock_hardware')
    
    declare_use_mock_hardware = DeclareLaunchArgument(
        'use_mock_hardware', 
        default_value='false', 
        description='Użyj wbudowanego mocka sprzętowego (bez fizycznego podłączenia)'
    )

    robot_description_content = Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]), ' ',
        PathJoinSubstitution([FindPackageShare('proxima_description'), 'robots', 'dynamixel_test.urdf.xacro']), ' ',
        'use_mock_hardware:=', use_mock_hardware
    ])
    
    robot_description = {
    'robot_description': ParameterValue(robot_description_content, value_type=str)
    }

    robot_controllers = PathJoinSubstitution([
        FindPackageShare('proxima_description'), 'config', 'dynamixel_test.yaml'
    ])

    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[robot_description, robot_controllers],
        output='both',
    )

    robot_state_pub_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='both',
        parameters=[robot_description],
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
    )

<<<<<<< HEAD
    forward_position_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['forward_position_controller', '--controller-manager', '/controller_manager'],
=======
    joint_trajectory_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_trajectory_controller', '--controller-manager', '/controller_manager'],
    )

    gripper_action_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['gripper_action_controller', '--controller-manager', '/controller_manager'],
>>>>>>> origin/dynamixel-test
    )

    return LaunchDescription([
        declare_use_mock_hardware,
        robot_state_pub_node,
        control_node,
        joint_state_broadcaster_spawner,
<<<<<<< HEAD
        forward_position_controller_spawner,
=======
        joint_trajectory_controller_spawner,
        gripper_action_controller_spawner
>>>>>>> origin/dynamixel-test
    ])