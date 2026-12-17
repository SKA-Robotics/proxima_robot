from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointJog
from geometry_msgs.msg import TwistStamped
from moveit_msgs.srv import ServoCommandType
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint


class RosCommandSender(Node):
    def __init__(
        self,
        cartesian_command_in_topic: str,
        joint_command_in_topic: str,
        gripper_trajectory_topic: str,
        gripper_joint_names: list[str],
        gripper_open_position: float,
        gripper_closed_position: float,
        servo_command_type_service: str,
        preset_publisher_topic: str,
        mobile_base_cmd_topic: str,
        use_sim_time: bool = False,
    ):
        super().__init__(
            'ros_command_sender',
            parameter_overrides=[
                Parameter('use_sim_time', Parameter.Type.BOOL, bool(use_sim_time))
            ],
        )

        self.twist_publisher = self.create_publisher(TwistStamped, cartesian_command_in_topic, 10)
        self.joint_publisher = self.create_publisher(JointJog, joint_command_in_topic, 10)
        self.gripper_client = ActionClient(self, FollowJointTrajectory, gripper_trajectory_topic)
        self.gripper_joint_names = list(gripper_joint_names)
        self.gripper_open_position = gripper_open_position
        self.gripper_closed_position = gripper_closed_position
        self._last_gripper_position = None
        self.servo_command_type_client = self.create_client(
            ServoCommandType, servo_command_type_service
        )
        # moveit_servo forgets the type when it restarts and a call can be lost on the
        # network, so the wanted type is re-sent from a timer instead of trusting a cache.
        self._servo_command_type_wanted = None
        self._servo_command_type = None  # last type confirmed by moveit_servo
        self._servo_command_type_pending_since = None
        self._servo_command_type_last_sent = None
        self.create_timer(0.5, self._sync_servo_command_type)
        self.preset_publisher = self.create_publisher(JointState, preset_publisher_topic, 10)
        self.cmd_vel_publisher = self.create_publisher(TwistStamped, mobile_base_cmd_topic, 10)

    def send_twist_command(self, twist_data: list[float], frame_id: str):
        command = TwistStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = frame_id
        command.twist.linear.x = twist_data[0]
        command.twist.linear.y = twist_data[1]
        command.twist.linear.z = twist_data[2]
        command.twist.angular.x = twist_data[3]
        command.twist.angular.y = twist_data[4]
        command.twist.angular.z = twist_data[5]
        self.twist_publisher.publish(command)

    def send_joint_command(self, joint_data: list[float], joint_names: list[str]):
        command = JointJog()
        command.header.stamp = self.get_clock().now().to_msg()
        command.velocities = joint_data
        command.joint_names = joint_names
        self.joint_publisher.publish(command)

    def send_gripper_command(self, gripper_cmd: float):
        # gripper_cmd: 0..1 closes proportionally, < 0 opens fully
        if gripper_cmd < 0.0:
            position = self.gripper_open_position
        else:
            position = self.gripper_open_position + min(gripper_cmd, 1.0) * (
                self.gripper_closed_position - self.gripper_open_position
            )

        if position == self._last_gripper_position:
            return
        if not self.gripper_client.server_is_ready():
            self.get_logger().warn(
                'Gripper trajectory action server is not available', throttle_duration_sec=5.0
            )
            return
        self._last_gripper_position = position

        # Both fingers move symmetrically; the controller interpolates from the current state
        point = JointTrajectoryPoint()
        point.positions = [position] * len(self.gripper_joint_names)
        point.time_from_start = Duration(sec=0, nanosec=500_000_000)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = self.gripper_joint_names
        goal.trajectory.points = [point]
        self.gripper_client.send_goal_async(goal)

    SERVO_TYPE_RESEND_PERIOD = 2.0  # [s] re-assert even when confirmed (servo may restart)
    SERVO_TYPE_CALL_TIMEOUT = 2.0  # [s] give up on an unanswered call and try again

    def set_servo_command_type(self, command_type: int):
        """Make moveit_servo expect JOINT_JOG / TWIST and keep it that way until changed."""
        if command_type == self._servo_command_type_wanted:
            return
        self._servo_command_type_wanted = command_type
        self._servo_command_type_pending_since = None
        self._sync_servo_command_type()

    def _sync_servo_command_type(self):
        wanted = self._servo_command_type_wanted
        if wanted is None:
            return
        now = self.get_clock().now()
        if self._servo_command_type_pending_since is not None:
            waited = (now - self._servo_command_type_pending_since).nanoseconds * 1e-9
            if waited < self.SERVO_TYPE_CALL_TIMEOUT:
                return
            self._servo_command_type_pending_since = None
        if not self.servo_command_type_client.service_is_ready():
            self._servo_command_type = None  # servo is gone; send again once it is back
            self.get_logger().warn(
                'moveit_servo switch_command_type service is not available',
                throttle_duration_sec=5.0,
            )
            return
        if wanted == self._servo_command_type and self._servo_command_type_last_sent is not None:
            since_sent = (now - self._servo_command_type_last_sent).nanoseconds * 1e-9
            if since_sent < self.SERVO_TYPE_RESEND_PERIOD:
                return

        request = ServoCommandType.Request()
        request.command_type = wanted
        self._servo_command_type_pending_since = now
        self._servo_command_type_last_sent = now
        future = self.servo_command_type_client.call_async(request)
        future.add_done_callback(
            lambda f, requested=wanted: self._on_servo_command_type(f, requested)
        )

    def _on_servo_command_type(self, future, requested: int):
        if requested != self._servo_command_type_wanted:
            return  # answer to an outdated request; the timer sends the current one
        self._servo_command_type_pending_since = None
        response = future.result()
        if response is not None and response.success:
            if self._servo_command_type != requested:
                self.get_logger().info(f'moveit_servo command type set to {requested}')
            self._servo_command_type = requested
        else:
            self._servo_command_type = None
            self.get_logger().error(
                f'moveit_servo refused command type {requested}', throttle_duration_sec=5.0
            )

    def send_preset_command(self, target_q: list[float]):
        command = JointState()
        command.position = target_q
        self.preset_publisher.publish(command)

    def send_drive_command(self, vx: float, vy: float, wz: float):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = float(vx)
        msg.twist.linear.y = float(vy)
        msg.twist.angular.z = float(wz)
        self.cmd_vel_publisher.publish(msg)
