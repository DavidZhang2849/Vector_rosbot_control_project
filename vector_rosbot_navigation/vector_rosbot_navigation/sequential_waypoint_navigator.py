"""Navigate through verified named poses, dwelling between Nav2 goals.

The eight-waypoint inspection keeps the RGB-D camera and the YOLO detector
enabled for the whole run, so by default this node never touches the
``/vector/perception/set_enabled`` gate. Set ``manage_camera:=true`` to restore
the old per-waypoint open/close behaviour.
"""

from pathlib import Path
from typing import Any, Dict, List, Tuple

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import SetBool


DEFAULT_ROUTE = [
    "living_room_scantable_1.1",
    "living_room_scantable_2.1",
    "living_room_scantable_2.2",
    "living_room_scantable_3.1",
    "living_room_scantable_3.2",
    "living_room_scantable_4.1",
    "living_room_scantable_4.2",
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


def nonnegative_wait_seconds(value: Any) -> float:
    """Accept the configured dwell duration without imposing an old 5 s floor."""
    return max(0.0, float(value))


class SequentialWaypointNavigator(Node):
    """Send one NavigateToPose goal at a time in a fixed, verified order."""

    WAITING_FOR_NAV2 = "waiting_for_nav2"
    SENDING = "sending"
    NAVIGATING = "navigating"
    ENABLING_CAMERA = "enabling_camera"
    DWELLING = "dwelling"
    DISABLING_CAMERA = "disabling_camera"
    COMPLETE = "complete"
    ERROR = "error"

    def __init__(self, **kwargs) -> None:
        super().__init__("sequential_waypoint_navigator", **kwargs)

        self.declare_parameter("regions_file", "")
        self.declare_parameter("route", DEFAULT_ROUTE)
        self.declare_parameter("wait_seconds", 2.0)
        self.declare_parameter("navigate_action", "/navigate_to_pose")
        self.declare_parameter(
            "status_topic", "/vector/navigation/sequence_status"
        )
        self.declare_parameter(
            "perception_enable_service", "/vector/perception/set_enabled"
        )
        # Continuous inspection keeps recognition on, so default to leaving the
        # camera gate alone. manage_camera:=true restores per-waypoint gating.
        self.declare_parameter("manage_camera", False)
        # A discovered action server is not necessarily an active one: sending
        # the first goal while Nav2 is still configuring gets it rejected.
        self.declare_parameter("nav2_state_service", "/bt_navigator/get_state")
        self.declare_parameter("maximum_goal_retries", 5)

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
        self.wait_seconds = nonnegative_wait_seconds(
            self.get_parameter("wait_seconds").value
        )
        self.manage_camera = bool(self.get_parameter("manage_camera").value)
        self.maximum_goal_retries = max(
            0, int(self.get_parameter("maximum_goal_retries").value)
        )
        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.status_publisher = self.create_publisher(
            String, str(self.get_parameter("status_topic").value), status_qos
        )
        self.client = ActionClient(
            self,
            NavigateToPose,
            str(self.get_parameter("navigate_action").value),
        )
        self.perception_client = self.create_client(
            SetBool,
            str(self.get_parameter("perception_enable_service").value),
        )
        self.nav2_state_client = self.create_client(
            GetState, str(self.get_parameter("nav2_state_service").value)
        )

        self.state = self.WAITING_FOR_NAV2
        self.current_index = 0
        self.active_goal = None
        self.arrived_at = None
        self.frame_id = ""
        self.regions: Dict[str, Dict[str, Any]] = {}
        self.goal_retries = 0
        self._nav2_active = False
        self._nav2_state_pending = False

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
        self.state_timer = self.create_timer(0.5, self._poll_nav2_state)

    def _poll_nav2_state(self) -> None:
        """Track whether the Nav2 bt_navigator lifecycle node is ACTIVE."""
        if self._nav2_state_pending:
            return
        if not self.nav2_state_client.service_is_ready():
            self._nav2_active = False
            return
        self._nav2_state_pending = True
        future = self.nav2_state_client.call_async(GetState.Request())
        future.add_done_callback(self._nav2_state_response)

    def _nav2_state_response(self, future) -> None:
        self._nav2_state_pending = False
        try:
            response = future.result()
        except Exception:  # transport failure: re-check on the next poll
            self._nav2_active = False
            return
        self._nav2_active = (
            response.current_state.id == State.PRIMARY_STATE_ACTIVE
        )

    def _tick(self) -> None:
        if self.state == self.WAITING_FOR_NAV2:
            if not self.client.server_is_ready():
                self.get_logger().info(
                    "Waiting for the Nav2 navigate_to_pose action server.",
                    throttle_duration_sec=5.0,
                )
                return
            if self.manage_camera and not self.perception_client.service_is_ready():
                self.get_logger().info(
                    "Waiting for the camera recognition enable service.",
                    throttle_duration_sec=5.0,
                )
                return
            if not self._nav2_active:
                self.get_logger().info(
                    "Waiting for the Nav2 bt_navigator to become active.",
                    throttle_duration_sec=5.0,
                )
                return
            self._send_current_goal()
            return

        if self.state != self.DWELLING or self.arrived_at is None:
            return

        elapsed = (self.get_clock().now() - self.arrived_at).nanoseconds / 1e9
        if elapsed >= self.wait_seconds:
            if self.manage_camera:
                self.state = self.DISABLING_CAMERA
                self._set_camera(False, self._camera_disabled)
            else:
                self._advance()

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
        name = self.route[self.current_index]
        try:
            goal_handle = future.result()
        except Exception as error:  # rclpy future surfaces transport failures here
            self._fail(f"Failed to send '{name}': {error}")
            return

        if not goal_handle.accepted:
            if self.goal_retries < self.maximum_goal_retries:
                # Nav2 can still be activating; wait for ACTIVE and try again.
                self.goal_retries += 1
                self.active_goal = None
                self._nav2_active = False
                self.state = self.WAITING_FOR_NAV2
                self.get_logger().warning(
                    f"Nav2 rejected '{name}'; retry "
                    f"{self.goal_retries}/{self.maximum_goal_retries} once "
                    "bt_navigator is active."
                )
                return
            self._fail(
                f"Nav2 rejected '{name}' {self.goal_retries + 1} times."
            )
            return

        self.goal_retries = 0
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

        self._publish_status("arrived", name)
        if self.manage_camera:
            self.state = self.ENABLING_CAMERA
            self.get_logger().info(
                f"Arrived at '{name}'; enabling camera recognition."
            )
            self._set_camera(True, self._camera_enabled)
        else:
            self.arrived_at = self.get_clock().now()
            self.state = self.DWELLING
            self.get_logger().info(
                f"Arrived at '{name}'; recognition stays on. "
                f"Observing for {self.wait_seconds:.1f} s."
            )

    def _advance(self) -> None:
        name = self.route[self.current_index]
        # Mark the exact end of this waypoint's dwell period. The scoring node
        # freezes its stable-object snapshot on this event, before any later
        # camera observations can alter the answer JSON.
        self._publish_status("observation_complete", name)
        self.current_index += 1
        self.arrived_at = None
        if self.current_index >= len(self.route):
            self.state = self.COMPLETE
            self.get_logger().info("All route waypoints completed.")
            self._publish_status("complete", name)
        else:
            self._send_current_goal()

    def _set_camera(self, enabled: bool, callback) -> None:
        request = SetBool.Request()
        request.data = enabled
        future = self.perception_client.call_async(request)
        future.add_done_callback(callback)

    def _camera_enabled(self, future) -> None:
        name = self.route[self.current_index]
        try:
            response = future.result()
        except Exception as error:
            self._fail(f"Could not enable camera recognition at '{name}': {error}")
            return
        if not response.success:
            self._fail(
                f"Could not enable camera recognition at '{name}': {response.message}"
            )
            return
        self.arrived_at = self.get_clock().now()
        self.state = self.DWELLING
        self.get_logger().info(
            f"Camera on at '{name}'; recognising for {self.wait_seconds:.1f} s."
        )
        self._publish_status("camera_on", name)

    def _camera_disabled(self, future) -> None:
        name = self.route[self.current_index]
        try:
            response = future.result()
        except Exception as error:
            self._fail(f"Could not disable camera recognition at '{name}': {error}")
            return
        if not response.success:
            self._fail(
                f"Could not disable camera recognition at '{name}': {response.message}"
            )
            return

        self.get_logger().info(f"Camera off after scanning '{name}'.")
        self._publish_status("camera_off", name)
        self._advance()

    def _fail(self, detail: str) -> None:
        camera_may_be_on = self.state in (
            self.ENABLING_CAMERA,
            self.DWELLING,
            self.DISABLING_CAMERA,
        )
        self.active_goal = None
        self.state = self.ERROR
        if (
            self.manage_camera
            and camera_may_be_on
            and self.perception_client.service_is_ready()
        ):
            request = SetBool.Request()
            request.data = False
            self.perception_client.call_async(request)
        self.get_logger().error(detail)
        self._publish_status("error", detail)

    def _publish_status(self, outcome: str, detail: str) -> None:
        message = String()
        message.data = f"{outcome}:{detail}"
        self.status_publisher.publish(message)


def main(args=None) -> None:
    rclpy.init(args=args)
    # This executable is the manual simulation entry point. Make the documented
    # command work without an extra ``--ros-args -p use_sim_time:=true`` suffix.
    node = SequentialWaypointNavigator(
        parameter_overrides=[Parameter("use_sim_time", value=True)]
    )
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
