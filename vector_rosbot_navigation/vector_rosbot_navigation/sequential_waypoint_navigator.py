"""Navigate through verified named poses, dwelling between Nav2 goals."""

from pathlib import Path
from typing import Any, Dict, List, Tuple

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String


DEFAULT_ROUTE = [
    "living_room_scantable_1",
    "living_room_scantable_2",
    "living_room_scantable_3",
    "living_room_scantable_4",
    "dining_table_approach",
]


def load_verified_route(
    path: Path, route: List[str]
) -> Tuple[str, Dict[str, Dict[str, Any]]]:
    """Load and validate the exact named route before any robot motion."""
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    except (OSError, yaml.YAMLError) as error:
        raise ValueError(f"Cannot load regions file {path}: {error}") from error

    frame_id = str(data.get("frame_id", "")).strip()
    regions = data.get("regions", {})
    if not frame_id:
        raise ValueError("regions file has no frame_id")
    if not isinstance(regions, dict):
        raise ValueError("regions must be a mapping")
    if not route:
        raise ValueError("route must contain at least one region")
    if len(route) != len(set(route)):
        raise ValueError("route contains duplicate region names")

    selected: Dict[str, Dict[str, Any]] = {}
    for name in route:
        region = regions.get(name)
        if not isinstance(region, dict):
            raise ValueError(f"Unknown region '{name}'")
        if not bool(region.get("verified", False)):
            raise ValueError(f"Region '{name}' is not enabled (verified: false)")

        position = region.get("position", [])
        orientation = region.get("orientation", [])
        if len(position) != 3 or len(orientation) != 4:
            raise ValueError(f"Region '{name}' has malformed coordinates")
        try:
            position = [float(value) for value in position]
            orientation = [float(value) for value in orientation]
        except (TypeError, ValueError) as error:
            raise ValueError(f"Region '{name}' has non-numeric coordinates") from error

        quaternion_norm = sum(value * value for value in orientation) ** 0.5
        if abs(quaternion_norm - 1.0) > 1e-3:
            raise ValueError(
                f"Region '{name}' quaternion norm is {quaternion_norm:.6f}, not 1"
            )
        selected[name] = {
            "position": position,
            "orientation": orientation,
        }

    return frame_id, selected


class SequentialWaypointNavigator(Node):
    """Send one NavigateToPose goal at a time in a fixed, verified order."""

    WAITING_FOR_NAV2 = "waiting_for_nav2"
    SENDING = "sending"
    NAVIGATING = "navigating"
    DWELLING = "dwelling"
    COMPLETE = "complete"
    ERROR = "error"

    def __init__(self) -> None:
        super().__init__("sequential_waypoint_navigator")

        self.declare_parameter("regions_file", "")
        self.declare_parameter("route", DEFAULT_ROUTE)
        self.declare_parameter("wait_seconds", 5.0)
        self.declare_parameter("navigate_action", "/navigate_to_pose")
        self.declare_parameter(
            "status_topic", "/vector/navigation/sequence_status"
        )

        configured_path = str(self.get_parameter("regions_file").value)
        if configured_path:
            regions_path = Path(configured_path)
        else:
            regions_path = (
                Path(get_package_share_directory("vector_rosbot_mapping"))
                / "config"
                / "regions.yaml"
            )

        self.route = [str(name) for name in self.get_parameter("route").value]
        self.wait_seconds = max(
            5.0, float(self.get_parameter("wait_seconds").value)
        )
        self.status_publisher = self.create_publisher(
            String, str(self.get_parameter("status_topic").value), 10
        )
        self.client = ActionClient(
            self,
            NavigateToPose,
            str(self.get_parameter("navigate_action").value),
        )

        self.state = self.WAITING_FOR_NAV2
        self.current_index = 0
        self.active_goal = None
        self.arrived_at = None
        self.frame_id = ""
        self.regions: Dict[str, Dict[str, Any]] = {}

        try:
            self.frame_id, self.regions = load_verified_route(
                regions_path, self.route
            )
        except ValueError as error:
            self.state = self.ERROR
            self.get_logger().error(str(error))
            self._publish_status("error", str(error))
        else:
            self.get_logger().info(
                "Verified Nav2 route: " + " -> ".join(self.route)
            )
            self._publish_status("ready", self.route[0])

        self.timer = self.create_timer(0.1, self._tick)

    def _tick(self) -> None:
        if self.state == self.WAITING_FOR_NAV2:
            if self.client.server_is_ready():
                self._send_current_goal()
            return

        if self.state != self.DWELLING or self.arrived_at is None:
            return

        elapsed = (self.get_clock().now() - self.arrived_at).nanoseconds / 1e9
        if elapsed >= self.wait_seconds:
            self.current_index += 1
            self.arrived_at = None
            if self.current_index >= len(self.route):
                self.state = self.COMPLETE
                self.get_logger().info("All route waypoints completed.")
                self._publish_status("complete", self.route[-1])
            else:
                self._send_current_goal()
        else:
            # No waypoint task is run yet; keep waiting until five seconds pass.
            return

    def _send_current_goal(self) -> None:
        name = self.route[self.current_index]
        region = self.regions[name]
        position = region["position"]
        orientation = region["orientation"]

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = position[0]
        goal.pose.pose.position.y = position[1]
        goal.pose.pose.position.z = position[2]
        goal.pose.pose.orientation.x = orientation[0]
        goal.pose.pose.orientation.y = orientation[1]
        goal.pose.pose.orientation.z = orientation[2]
        goal.pose.pose.orientation.w = orientation[3]

        self.state = self.SENDING
        self.get_logger().info(
            f"Sending waypoint {self.current_index + 1}/{len(self.route)}: '{name}'."
        )
        self._publish_status("started", name)
        future = self.client.send_goal_async(goal)
        future.add_done_callback(self._goal_response)

    def _goal_response(self, future) -> None:
        try:
            goal_handle = future.result()
        except Exception as error:  # rclpy future surfaces transport failures here
            self._fail(f"Failed to send '{self.route[self.current_index]}': {error}")
            return

        if not goal_handle.accepted:
            self._fail(f"Nav2 rejected '{self.route[self.current_index]}'.")
            return

        self.active_goal = goal_handle
        self.state = self.NAVIGATING
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._result)

    def _result(self, future) -> None:
        name = self.route[self.current_index]
        try:
            wrapped_result = future.result()
        except Exception as error:  # rclpy future surfaces transport failures here
            self._fail(f"Failed to receive result for '{name}': {error}")
            return

        self.active_goal = None
        if wrapped_result.status != GoalStatus.STATUS_SUCCEEDED:
            self._fail(
                f"Navigation to '{name}' ended with status {wrapped_result.status}."
            )
            return

        self.arrived_at = self.get_clock().now()
        self.state = self.DWELLING
        self.get_logger().info(
            f"Arrived at '{name}'; waiting {self.wait_seconds:.1f} s."
        )
        self._publish_status("arrived", name)

    def _fail(self, detail: str) -> None:
        self.active_goal = None
        self.state = self.ERROR
        self.get_logger().error(detail)
        self._publish_status("error", detail)

    def _publish_status(self, outcome: str, detail: str) -> None:
        message = String()
        message.data = f"{outcome}:{detail}"
        self.status_publisher.publish(message)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SequentialWaypointNavigator()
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
