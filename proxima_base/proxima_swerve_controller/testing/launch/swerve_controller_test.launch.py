from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_mock_hardware = LaunchConfiguration('use_mock_hardware')

    robot_description = {
        'robot_description': ParameterValue(
            Command(
                [
                    PathJoinSubstitution([FindExecutable(name='xacro')]),
                    ' ',
                    PathJoinSubstitution(
                        [
                            FindPackageShare('proxima_swerve_controller'),
                            'testing',
                            'urdf',
                            'swerve_controller_test.urdf.xacro',
                        ]
                    ),
                    ' use_mock_hardware:=',
                    use_mock_hardware,
                ]
            ),
            value_type=str,
        )
    }

    controller_config = PathJoinSubstitution(
        [
            FindPackageShare('proxima_swerve_controller'),
            'testing',
            'config',
            'swerve_controller_test_controllers.yaml',
        ]
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[robot_description],
        output='both',
    )

    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[robot_description, controller_config],
        output='both',
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager',
            '/controller_manager',
        ],
        output='both',
    )

    swerve_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'proxima_swerve_controller',
            '--controller-manager',
            '/controller_manager',
        ],
        output='both',
    )

    robot_steering = Node(
        package='rqt_robot_steering',
        executable='rqt_robot_steering',
        name='proxima_robot_steering',
        output='screen',
        remappings=[
            (
                '/cmd_vel',
                '/proxima_swerve_controller/cmd_vel',
            ),
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'use_mock_hardware',
                default_value='true',
            ),
            robot_state_publisher,
            control_node,
            joint_state_broadcaster_spawner,
            robot_steering,
            RegisterEventHandler(
                OnProcessExit(
                    target_action=joint_state_broadcaster_spawner,
                    on_exit=[swerve_controller_spawner],
                )
            ),
        ]
    )
