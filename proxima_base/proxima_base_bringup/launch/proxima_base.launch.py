from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import (
    Command,
    FindExecutable,
    IfElseSubstitution,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

PACKAGE = 'proxima_base_bringup'

NAMESPACE = 'base'
CONTROLLER_MANAGER = f'/{NAMESPACE}/controller_manager'


def _tf_remappings(publish_tf):
    return [
        (topic, IfElseSubstitution(publish_tf, topic, f'/{NAMESPACE}{topic}_unused'))
        for topic in ('/tf', '/tf_static')
    ]


def _spawner(controller, *extra_args, condition=None):
    return Node(
        package='controller_manager',
        executable='spawner',
        namespace=NAMESPACE,
        arguments=[
            controller,
            *extra_args,
            '--controller-manager',
            CONTROLLER_MANAGER,
            '--controller-manager-timeout',
            '30',
        ],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        output='both',
        condition=condition,
    )


def generate_launch_description():
    declared_args = [
        DeclareLaunchArgument(
            'ros2_control_hardware_type',
            default_value='real',
            choices=['real', 'mock_components'],
            description='real: napędy MAB przez CANdle | mock_components: mock',
        ),
        DeclareLaunchArgument(
            'candle_serial',
            default_value='209337924B31',
            description='Numer seryjny CANdle (candletool candle discover); pusty = pierwszy',
        ),
        DeclareLaunchArgument(
            'can_datarate',
            default_value='2M',
            description='Datarate CAN FD: 1M, 2M, 5M albo 8M (jak w configu napędów)',
        ),
        DeclareLaunchArgument(
            'modules_file',
            default_value=PathJoinSubstitution(
                [FindPackageShare('proxima_description'), 'config', 'swerve_modules.yaml']
            ),
            description='YAML z modułami i CAN ID napędów (kontroler potrzebuje wszystkich 4)',
        ),
        DeclareLaunchArgument(
            'activate_controller',
            default_value='true',
            description='false = proxima_swerve_controller załadowany jako nieaktywny',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Czas z /clock. Na prawdziwym robocie musi być false.',
        ),
        DeclareLaunchArgument('use_rviz', default_value='false', description='Uruchom RViz'),
        DeclareLaunchArgument(
            'publish_tf',
            default_value='true',
            description='false = robot_state_publisher bez TF (TF całego robota publikuje '
            'proxima_bringup)',
        ),
    ]

    use_sim_time = {'use_sim_time': LaunchConfiguration('use_sim_time')}

    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name='xacro')]),
            ' ',
            PathJoinSubstitution([FindPackageShare(PACKAGE), 'urdf', 'proxima_base.urdf.xacro']),
            ' ros2_control_hardware_type:=',
            LaunchConfiguration('ros2_control_hardware_type'),
            ' candle_serial:=',
            LaunchConfiguration('candle_serial'),
            ' can_datarate:=',
            LaunchConfiguration('can_datarate'),
            ' modules_file:=',
            LaunchConfiguration('modules_file'),
        ]
    )
    robot_description = {
        'robot_description': ParameterValue(robot_description_content, value_type=str)
    }

    controllers_file = PathJoinSubstitution(
        [FindPackageShare(PACKAGE), 'config', 'proxima_base_controllers.yaml']
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=NAMESPACE,
        output='both',
        parameters=[robot_description, use_sim_time],
        remappings=_tf_remappings(LaunchConfiguration('publish_tf')),
    )

    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        namespace=NAMESPACE,
        output='both',
        parameters=[controllers_file, use_sim_time],
    )

    joint_state_broadcaster_spawner = _spawner('joint_state_broadcaster')

    swerve_controller_spawner = _spawner(
        'proxima_swerve_controller',
        condition=IfCondition(LaunchConfiguration('activate_controller')),
    )
    swerve_controller_inactive_spawner = _spawner(
        'proxima_swerve_controller',
        '--inactive',
        condition=UnlessCondition(LaunchConfiguration('activate_controller')),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='log',
        parameters=[use_sim_time],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    after_joint_state_broadcaster = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[swerve_controller_spawner, swerve_controller_inactive_spawner],
        )
    )

    return LaunchDescription(
        declared_args
        + [
            robot_state_publisher,
            control_node,
            joint_state_broadcaster_spawner,
            after_joint_state_broadcaster,
            rviz,
        ]
    )
