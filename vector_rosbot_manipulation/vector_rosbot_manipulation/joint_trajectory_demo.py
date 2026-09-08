"""Send one conservative joint trajectory only when explicitly enabled."""

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectoryPoint


class JointTrajectoryDemo(Node):
    def __init__(self) -> None:
        super().__init__("joint_trajectory_demo")
        self.declare_parameter("enabled", False)
        self.declare_parameter(
            "action_name",
            "/manipulator_controller/follow_joint_trajectory",
        )
        self.declare_parameter(
            "joint_names", ["joint1", "joint2", "joint3", "joint4"]
        )
        self.declare_parameter("positions", [0.0, -0.5, 0.35, 0.15])
        self.declare_parameter("duration_sec", 4.0)

        self.enabled = bool(self.get_parameter("enabled").value)
        self.joint_names = list(self.get_parameter("joint_names").value)
        self.positions = [
            float(value) for value in self.get_parameter("positions").value
        ]
        self.duration = max(
            1.0, float(self.get_parameter("duration_sec").value)
        )
        action_name = str(self.get_parameter("action_name").value)
        self.client = ActionClient(self, FollowJointTrajectory, action_name)
        self.sent = False
        self.timer = self.create_timer(0.5, self._try_send)

        if not self.enabled:
            self.get_logger().info(
                "Joint trajectory demo disabled. Verify simulation and joint names "
                "before setting enabled:=true."
            )

    def _try_send(self) -> None:
        if not self.enabled or self.sent:
            return
        if len(self.joint_names) != len(self.positions):
            self.get_logger().error(
                "joint_names and positions must have the same length."
            )
            self.sent = True
            return
        if not self.client.wait_for_server(timeout_sec=0.1):
            self.get_logger().info(
                "Waiting for FollowJointTrajectory action server...",
                throttle_duration_sec=5.0,
            )
            return

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = self.joint_names
        point = JointTrajectoryPoint()
        point.positions = self.positions
        whole_seconds = int(self.duration)
        point.time_from_start.sec = whole_seconds
        point.time_from_start.nanosec = int(
            (self.duration - whole_seconds) * 1e9
        )
        goal.trajectory.points = [point]

        self.sent = True
        self.get_logger().warning(
            "Sending the explicitly enabled demo trajectory."
        )
        future = self.client.send_goal_async(goal)
        future.add_done_callback(self._goal_response)

    def _goal_response(self, future) -> None:
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Manipulator controller rejected the goal.")
            return
        goal_handle.get_result_async().add_done_callback(self._result)

    def _result(self, future) -> None:
        wrapped = future.result()
        error_code = wrapped.result.error_code
        if error_code == FollowJointTrajectory.Result.SUCCESSFUL:
            self.get_logger().info("Joint trajectory finished successfully.")
        else:
            self.get_logger().error(
                f"Joint trajectory failed with controller error {error_code}."
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = JointTrajectoryDemo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
