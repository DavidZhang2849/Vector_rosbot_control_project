"""A cancellable dry-run PickPlace server used before MoveIt 2 is connected."""

import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from vector_rosbot_interfaces.action import PickPlace


class MockPickPlaceServer(Node):
    PHASES = (
        "STOW_CHECK",
        "PREGRASP",
        "APPROACH",
        "CLOSE_GRIPPER",
        "LIFT",
        "PLACE",
        "RETREAT",
        "STOW",
    )

    def __init__(self) -> None:
        super().__init__("mock_pick_place_server")
        self.declare_parameter("enabled", True)
        self.declare_parameter("phase_delay", 0.25)
        self.enabled = bool(self.get_parameter("enabled").value)
        self.phase_delay = max(
            0.0, float(self.get_parameter("phase_delay").value)
        )
        self.server = ActionServer(
            self,
            PickPlace,
            "/vector/manipulation/pick_place",
            execute_callback=self._execute,
            goal_callback=self._goal,
            cancel_callback=self._cancel,
            callback_group=ReentrantCallbackGroup(),
        )
        self.get_logger().warning(
            "Mock PickPlace server is active: it never commands hardware."
        )

    def _goal(self, goal_request):
        if not self.enabled:
            return GoalResponse.REJECT
        if not goal_request.target_pose.header.frame_id:
            self.get_logger().error("Rejecting target without frame_id.")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel(self, goal_handle):
        del goal_handle
        return CancelResponse.ACCEPT

    def _execute(self, goal_handle):
        result = PickPlace.Result()
        feedback = PickPlace.Feedback()

        for index, phase in enumerate(self.PHASES, start=1):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                result.success = False
                result.error_code = 1
                result.message = f"Mock sequence canceled during {phase}."
                return result

            feedback.phase = phase
            feedback.progress = index / len(self.PHASES)
            goal_handle.publish_feedback(feedback)
            self.get_logger().info(f"MOCK phase: {phase}")
            # This is a mock only. A real server waits for MoveIt/controller
            # action results instead of sleeping.
            time.sleep(self.phase_delay)

        goal_handle.succeed()
        result.success = True
        result.error_code = 0
        result.message = (
            "Dry-run complete. No robot or object was moved."
        )
        return result

    def destroy_node(self):
        self.server.destroy()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MockPickPlaceServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
