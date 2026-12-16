from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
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

CONFIGURATION = {
    'all': {
        'base': True,
        'manip': True,
        'xacro_args': ' manipulator:=6DOF',
        'joint_state_sources': ['/base/joint_states', '/manip/joint_states'],
    },
    'base': {
        'base': True,
        'manip': False,
        'xacro_args': ' manipulator:=none',
        'joint_state_sources': ['/base/joint_states'],
    },
    'manip': {
        'base': False,
        'manip': True,
        'xacro_args': ' manipulator:=6DOF manipulator_only:=true',
        'joint_state_sources': ['/manip/joint_states'],
    },
}


def _include(package, launch_file, launch_arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare(package), 'launch', launch_file])
        ),
        launch_arguments=launch_arguments.items(),
    )


def _launch_parts(context):
    parts = CONFIGURATION[LaunchConfiguration('configuration').perform(context)]
    use_sim_time = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    actions = []

    if parts['base']:
        actions.append(
            _include(
                'proxima_base_bringup',
                'proxima_base.launch.py',
                {
                    'ros2_control_hardware_type': IfElseSubstitution(
                        LaunchConfiguration('use_mock'), 'mock_components', 'real'
                    ),
                    'activate_controller': 'true',
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    'use_rviz': 'false',
                    'publish_tf': 'false',
                },
            )
        )

    if parts['manip']:
        actions.append(
            _include(
                'proxima_manip_bringup',
                'proxima_manip.launch.py',
                {
                    'use_mock': LaunchConfiguration('use_mock'),
                    'launch_move_group': 'true',
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    'use_rviz': 'false',
                    'publish_tf': 'false',
                },
            )
        )

    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name='xacro')]),
            ' ',
            PathJoinSubstitution(
                [FindPackageShare('proxima_description'), 'robots', 'proxima.urdf.xacro']
            ),
            parts['xacro_args'],
        ]
    )
    robot_description = {
        'robot_description': ParameterValue(robot_description_content, value_type=str)
    }

    actions += [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='both',
            parameters=[robot_description, {'publish_frequency': 100.0}, use_sim_time],
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            output='both',
            parameters=[
                {'source_list': parts['joint_state_sources'], 'rate': 100.0},
                use_sim_time,
            ],
        ),
    ]
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'configuration',
                default_value='all',
                choices=list(CONFIGURATION),
                description='Which configuration to bring up: all, base or manip',
            ),
            DeclareLaunchArgument(
                'use_mock',
                default_value='false',
                choices=['true', 'false'],
                description='true: mock_components/GenericSystem instead of the motors',
            ),
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='false',
                description='Use time from /clock. Must be false on the real robot.',
            ),
            OpaqueFunction(function=_launch_parts),
        ]
    )
