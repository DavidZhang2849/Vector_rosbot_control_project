"""Translate a human-readable region name into a Nav2 NavigateToPose goal."""

from pathlib import Path
from typing import Any, Dict

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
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
        self._pending_region = ""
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
        if self.active_goal is not None:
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
        self._publish_status("started", name)
        future = self.client.send_goal_async(goal, feedback_callback=self._feedback)
        future.add_done_callback(self._goal_response)

    def _goal_response(self, future) -> None:
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error(f"Nav2 rejected the goal for region '{self._pending_region}'.")
            self._publish_status("failed", self._pending_region)
            return

        self.active_goal = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._result)

    def _feedback(self, feedback_message) -> None:
        # Keep this callback lightweight; Nav2 feedback can arrive frequently.
        distance = feedback_message.feedback.distance_remaining
        self.get_logger().debug(f"Distance remaining: {distance:.2f} m")

    def _result(self, future) -> None:
        wrapped_result = future.result()
        status = wrapped_result.status
        self.active_goal = None
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info("Navigation succeeded.")
            self._publish_status("succeeded", self._pending_region)
        else:
            self.get_logger().error(f"Navigation ended with status code {status}.")
            self._publish_status("failed", self._pending_region)

    def _cancel(self, request, response):
        del request
        if self.active_goal is None:
            response.success = False
            response.message = "No active navigation goal."
            return response

        self._publish_status("cancelled", self._pending_region)
        self.active_goal.cancel_goal_async()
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
