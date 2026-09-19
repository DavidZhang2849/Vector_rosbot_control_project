"""Translate a human-readable region name into a Nav2 NavigateToPose goal."""

from pathlib import Path
from typing import Any, Dict

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import NavigateToPose, Spin
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger


class NamedNavigationClient(Node):
    def __init__(self) -> None:
        super().__init__("named_navigation_client")

        self.declare_parameter("regions_file", "")
        self.declare_parameter("request_topic", "/vector/navigation/request_region")
        self.declare_parameter("navigate_action", "/navigate_to_pose")
        self.declare_parameter("status_topic", "/vector/navigation/status")
        self.declare_parameter("allow_unverified_regions", False)
        self.declare_parameter("recovery_max_retries", 3)
        self.declare_parameter("recovery_spin_enabled", True)
        self.declare_parameter("recovery_spin_action", "/spin")
        self.declare_parameter("recovery_spin_yaw", 3.141592653589793)
        self.declare_parameter("recovery_spin_timeout", 20.0)

        configured_path = str(self.get_parameter("regions_file").value)
        if configured_path:
            path = Path(configured_path)
        else:
            path = (
                Path(get_package_share_directory("vector_rosbot_mapping"))
                / "config"
                / "regions.yaml"
            )

        self.frame_id = "map"
        self.regions: Dict[str, Dict[str, Any]] = {}
        self._load_regions(path)
        self.allow_unverified = bool(
            self.get_parameter("allow_unverified_regions").value
        )

        request_topic = str(self.get_parameter("request_topic").value)
        action_name = str(self.get_parameter("navigate_action").value)
        status_topic = str(self.get_parameter("status_topic").value)
        self.client = ActionClient(self, NavigateToPose, action_name)
        self.recovery_spin_action = str(
            self.get_parameter("recovery_spin_action").value
        )
        self.spin_client = ActionClient(self, Spin, self.recovery_spin_action)
        self.subscription = self.create_subscription(
            String, request_topic, self._on_request, 10
        )
        # Surface navigation outcome so an orchestrator (competition_manager)
        # can sequence several named goals.  Values: started:<name>,
        # succeeded:<name>, failed:<name>, cancelled:<name>.
        self.status_publisher = self.create_publisher(String, status_topic, 10)
        self.cancel_service = self.create_service(
            Trigger, "/vector/navigation/cancel", self._cancel
        )
        self.active_goal = None
        self.recovery_goal = None
        self._goal_send_pending = False
        self._pending_region = ""
        self._pending_goal = None
        self._recovery_attempts = 0
        self._cancel_requested = False
        self.recovery_max_retries = max(
            0, int(self.get_parameter("recovery_max_retries").value)
        )
        self.recovery_spin_enabled = bool(
            self.get_parameter("recovery_spin_enabled").value
        )
        self.recovery_spin_yaw = abs(
            float(self.get_parameter("recovery_spin_yaw").value)
        )
        self.recovery_spin_timeout = max(
            0.1, float(self.get_parameter("recovery_spin_timeout").value)
        )
        self.get_logger().info(
            f"Send a std_msgs/String region name to {request_topic}."
        )

    def _load_regions(self, path: Path) -> None:
        try:
            data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        except (OSError, yaml.YAMLError) as error:
            self.get_logger().error(f"Cannot load {path}: {error}")
            return
        self.frame_id = str(data.get("frame_id", "map"))
        self.regions = dict(data.get("regions", {}))

    def _on_request(self, message: String) -> None:
        name = message.data.strip()
        if (
            self.active_goal is not None
            or self.recovery_goal is not None
            or self._goal_send_pending
        ):
            self.get_logger().warning("A navigation goal is already active.")
            return

        region = self.regions.get(name)
        if region is None:
            self.get_logger().error(
                f"Unknown region '{name}'. Known names: "
                f"{', '.join(sorted(self.regions)) or '(none)'}"
            )
            return

        if not region.get("verified", False) and not self.allow_unverified:
            self.get_logger().error(
                f"Region '{name}' is unverified. Measure it and set verified: true."
            )
            return

        # Nav2 lifecycle nodes take a few seconds to become active after the
        # launch.  Wait generously so a goal sent right after startup is not
        # rejected before bt_navigator is ready.
        if not self.client.wait_for_server(timeout_sec=30.0):
            self.get_logger().error(
                "Nav2 action server is unavailable. Start Nav2 and check lifecycle nodes."
            )
            self._publish_status("failed", name)
            return

        position = region.get("position", [])
        orientation = region.get("orientation", [])
        if len(position) != 3 or len(orientation) != 4:
            self.get_logger().error(f"Region '{name}' has malformed coordinates.")
            return

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(position[0])
        goal.pose.pose.position.y = float(position[1])
        goal.pose.pose.position.z = float(position[2])
        goal.pose.pose.orientation.x = float(orientation[0])
        goal.pose.pose.orientation.y = float(orientation[1])
        goal.pose.pose.orientation.z = float(orientation[2])
        goal.pose.pose.orientation.w = float(orientation[3])

        self.get_logger().info(f"Sending Nav2 goal for region '{name}'.")
        self._pending_region = name
        self._pending_goal = goal
        self._recovery_attempts = 0
        self._cancel_requested = False
        self._send_pending_goal()

    def _send_pending_goal(self) -> None:
        name = self._pending_region
        goal = self._pending_goal
        if goal is None:
            self._publish_status("failed", name)
            return
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        self._goal_send_pending = True
        self._publish_status("started", name)
        future = self.client.send_goal_async(goal, feedback_callback=self._feedback)
        future.add_done_callback(self._goal_response)

    def _goal_response(self, future) -> None:
        self._goal_send_pending = False
        try:
            goal_handle = future.result()
        except Exception as error:
            self._recover_or_fail(f"could not send navigation goal: {error}")
            return
        if not goal_handle.accepted:
            self.get_logger().error(f"Nav2 rejected the goal for region '{self._pending_region}'.")
            self._recover_or_fail("Nav2 rejected the navigation goal")
            return

        self.active_goal = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._result)

    def _feedback(self, feedback_message) -> None:
        # Keep this callback lightweight; Nav2 feedback can arrive frequently.
        distance = feedback_message.feedback.distance_remaining
        self.get_logger().debug(f"Distance remaining: {distance:.2f} m")

    def _result(self, future) -> None:
        try:
            wrapped_result = future.result()
        except Exception as error:
            self.active_goal = None
            self._recover_or_fail(f"could not receive navigation result: {error}")
            return
        status = wrapped_result.status
        self.active_goal = None
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info("Navigation succeeded.")
            self._recovery_attempts = 0
            self._publish_status("succeeded", self._pending_region)
        elif status == GoalStatus.STATUS_CANCELED:
            # A cancelled goal is a deliberate stop. Spinning and replanning
            # here would override the cancel, and the cancel service has
            # already reported the outcome to the orchestrator.
            self._pending_goal = None
            self._recovery_attempts = 0
            self.get_logger().info("Navigation goal was cancelled.")
            if not self._cancel_requested:
                self._publish_status("cancelled", self._pending_region)
            self._cancel_requested = False
        else:
            self.get_logger().error(f"Navigation ended with status code {status}.")
            self._recover_or_fail(f"navigation ended with status code {status}")

    def _recover_or_fail(self, detail: str) -> None:
        """Run a bounded clearing spin and then submit a fresh path request."""

        name = self._pending_region
        if (
            not self.recovery_spin_enabled
            or self._recovery_attempts >= self.recovery_max_retries
        ):
            self.get_logger().error(
                f"Navigation to '{name}' failed: {detail}; recovery exhausted."
            )
            self._publish_status("failed", name)
            return
        if self.recovery_spin_yaw <= 0.0:
            self.get_logger().error("recovery_spin_yaw must be positive")
            self._publish_status("failed", name)
            return
        if not self.spin_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error(
                f"Nav2 {self.recovery_spin_action} recovery server is unavailable."
            )
            self._publish_status("failed", name)
            return

        self._recovery_attempts += 1
        direction = 1.0 if self._recovery_attempts % 2 else -1.0
        goal = Spin.Goal()
        goal.target_yaw = direction * self.recovery_spin_yaw
        goal.time_allowance = Duration(
            seconds=self.recovery_spin_timeout
        ).to_msg()
        self.get_logger().warning(
            f"Navigation to '{name}' failed ({detail}); obstacle-clearing "
            f"rotation {self._recovery_attempts}/{self.recovery_max_retries} "
            "will run before a fresh plan."
        )
        self._publish_status("recovering", name)
        future = self.spin_client.send_goal_async(goal)
        future.add_done_callback(self._recovery_goal_response)

    def _recovery_goal_response(self, future) -> None:
        try:
            handle = future.result()
        except Exception as error:
            self.get_logger().error(f"Could not start rotation recovery: {error}")
            self._publish_status("failed", self._pending_region)
            return
        if not handle.accepted:
            self.get_logger().error("Nav2 rejected rotation recovery.")
            self._publish_status("failed", self._pending_region)
            return
        self.recovery_goal = handle
        future = handle.get_result_async()
        future.add_done_callback(self._recovery_result)

    def _recovery_result(self, future) -> None:
        try:
            wrapped_result = future.result()
        except Exception as error:
            self.recovery_goal = None
            self.get_logger().error(f"Rotation recovery failed: {error}")
            self._publish_status("failed", self._pending_region)
            return
        self.recovery_goal = None
        if self._cancel_requested:
            # The cancel service wins: never replan a stopped mission, even
            # when the clearing spin still reports success.
            self._cancel_requested = False
            self._pending_goal = None
            self.get_logger().info(
                "Rotation recovery finished after a cancel; not replanning."
            )
            return
        if wrapped_result.status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().error(
                "Rotation recovery ended with status code "
                f"{wrapped_result.status}."
            )
            self._publish_status("failed", self._pending_region)
            return
        self.get_logger().info(
            "Obstacle-clearing rotation succeeded; asking Nav2 for a fresh path."
        )
        self._send_pending_goal()

    def _cancel(self, request, response):
        del request
        if self.active_goal is None and self.recovery_goal is None:
            response.success = False
            response.message = "No active navigation goal."
            return response

        self._publish_status("cancelled", self._pending_region)
        self._cancel_requested = True
        if self.active_goal is not None:
            self.active_goal.cancel_goal_async()
        if self.recovery_goal is not None:
            self.recovery_goal.cancel_goal_async()
        response.success = True
        response.message = "Cancel request sent to Nav2."
        return response

    def _publish_status(self, outcome: str, region: str) -> None:
        message = String()
        message.data = f"{outcome}:{region}"
        self.status_publisher.publish(message)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = NamedNavigationClient()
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
