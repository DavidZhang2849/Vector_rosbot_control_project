"""Navigate through verified named poses, dwelling between Nav2 goals.

The nine-waypoint inspection keeps the RGB-D camera and the YOLO detector
enabled for the whole run, so by default this node never touches the
``/vector/perception/set_enabled`` gate. Set ``manage_camera:=true`` to restore
the old per-waypoint open/close behaviour.

The navigation order comes from ``vector_rosbot_mapping/config/regions.yaml``:
every region with ``verified: true`` and ``navigate`` not false is visited in
file order. The ``route`` parameter may override that with an explicit subset.

A region may list ``extra_orientations``. Those are extra views from the same
(x, y): after the first dwell the node rotates in place to each absolute heading
(via the Nav2 ``/spin`` action, using TF for the current yaw) and dwells again,
so several same-position scan headings stay one navigation waypoint instead of a
degenerate chain of goal poses.
"""

import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose, Spin
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener


def yaw_from_quaternion(orientation: Sequence[float]) -> float:
    """Planar yaw (rad) about z for a unit quaternion."""
    x, y, z, w = (float(value) for value in orientation)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def normalize_angle(angle: float) -> float:
    """Wrap an angle to (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def load_verified_route(
    path: Path, route: Optional[List[str]] = None
) -> Tuple[str, Dict[str, Dict[str, Any]]]:
    """Load and validate the route before any robot motion.

    An empty ``route`` makes the regions file the single source of truth: every
    region with ``verified: true`` and ``navigate`` not false is visited in file
    order.  ``start`` carries ``navigate: false`` so it stays a marker and is
    never driven to, while setting ``verified: false`` temporarily disables a
    pose.  A non-empty ``route`` is an explicit subset and is validated the same
    way.

    A region may carry ``extra_orientations``: additional quaternions observed
    in place after the first dwell, so several views that share one (x, y) stay
    a single navigation waypoint.
    """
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
    route = [str(name) for name in (route or [])]
    if len(route) != len(set(route)):
        raise ValueError("route contains duplicate region names")
    if not route:
        route = [
            name
            for name, region in regions.items()
            if isinstance(region, dict)
            and bool(region.get("verified", False))
            and bool(region.get("navigate", True))
        ]
        if not route:
            raise ValueError(
                "regions file lists no navigable region "
                "(needs verified: true and navigate not false)"
            )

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

        extras = region.get("extra_orientations", []) or []
        if not isinstance(extras, list):
            raise ValueError(
                f"Region '{name}' extra_orientations must be a list"
            )
        extra_orientations = []
        for index, extra in enumerate(extras):
            if not isinstance(extra, (list, tuple)) or len(extra) != 4:
                raise ValueError(
                    f"Region '{name}' extra_orientations[{index}] is not a "
                    "quaternion"
                )
            try:
                extra = [float(value) for value in extra]
            except (TypeError, ValueError) as error:
                raise ValueError(
                    f"Region '{name}' extra_orientations[{index}] is not numeric"
                ) from error
            extra_norm = sum(value * value for value in extra) ** 0.5
            if abs(extra_norm - 1.0) > 1e-3:
                raise ValueError(
                    f"Region '{name}' extra_orientations[{index}] quaternion "
                    f"norm is {extra_norm:.6f}, not 1"
                )
            extra_orientations.append(extra)

        selected[name] = {
            "position": position,
            "orientation": orientation,
            "extra_orientations": extra_orientations,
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
    ROTATING = "rotating"
    RECOVERING = "recovering"
    ENABLING_CAMERA = "enabling_camera"
    DWELLING = "dwelling"
    DISABLING_CAMERA = "disabling_camera"
    COMPLETE = "complete"
    ERROR = "error"

    def __init__(self, **kwargs) -> None:
        super().__init__("sequential_waypoint_navigator", **kwargs)

        self.declare_parameter("regions_file", "")
        self.declare_parameter("route", [])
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
        # A failed NavigateToPose result runs at most this many clearing
        # rotations before the waypoint is skipped; rejection retries while
        # Nav2 activates are counted separately so they cannot silently
        # consume the rotation budget.
        self.declare_parameter("recovery_max_retries", 1)
        self.declare_parameter("recovery_spin_enabled", True)
        self.declare_parameter("recovery_spin_action", "/spin")
        self.declare_parameter("recovery_spin_yaw", 3.141592653589793)
        self.declare_parameter("recovery_spin_timeout", 20.0)
        # An unreachable waypoint must not end the inspection route: after its
        # clearing rotation fails, move on to the next one.
        self.declare_parameter("skip_unreachable_waypoints", True)
        # Same /spin server, but for the in-place headings of a merged waypoint.
        self.declare_parameter("sweep_spin_timeout", 20.0)

        configured_path = str(self.get_parameter("regions_file").value)
        if configured_path:
            regions_path = Path(configured_path)
        else:
            regions_path = (
                Path(get_package_share_directory("vector_rosbot_mapping"))
                / "config"
                / "regions.yaml"
            )

        configured_route = [
            str(name) for name in self.get_parameter("route").value
        ]
        self.wait_seconds = nonnegative_wait_seconds(
            self.get_parameter("wait_seconds").value
        )
        self.manage_camera = bool(self.get_parameter("manage_camera").value)
        self.maximum_goal_retries = max(
            0, int(self.get_parameter("maximum_goal_retries").value)
        )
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
        self.skip_unreachable_waypoints = bool(
            self.get_parameter("skip_unreachable_waypoints").value
        )
        self.sweep_spin_timeout = max(
            0.1, float(self.get_parameter("sweep_spin_timeout").value)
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
        self.recovery_spin_action = str(
            self.get_parameter("recovery_spin_action").value
        )
        self.spin_client = ActionClient(self, Spin, self.recovery_spin_action)
        # Absolute sweep headings need the robot's real yaw in the map frame.
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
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
        self.route: List[str] = []
        self.regions: Dict[str, Dict[str, Any]] = {}
        self.goal_retries = 0
        self.recovery_attempts = 0
        self.recovery_goal = None
        self.sweep_index = 0
        self.sweep_goal = None
        self._commanded_yaw = 0.0
        self.skipped_waypoints: List[str] = []
        self._last_navigation_failure = ""
        self._nav2_active = False
        self._nav2_state_pending = False

        try:
            self.frame_id, self.regions = load_verified_route(
                regions_path, configured_route
            )
        except ValueError as error:
            self.state = self.ERROR
            self.get_logger().error(str(error))
            self._publish_status("error", str(error))
        else:
            # The loaded mapping preserves the resolved order, so it becomes the
            # navigation sequence whether it came from the file or an override.
            self.route = list(self.regions)
            self.get_logger().info(
                f"Verified Nav2 route ({len(self.route)}): "
                + " -> ".join(self.route)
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
            self._complete_dwell()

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

        self.active_goal = goal_handle
        # The rejection retry is only a startup race; a freshly accepted goal
        # starts from a clean slate.
        self.goal_retries = 0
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
        if wrapped_result.status == GoalStatus.STATUS_CANCELED:
            # A cancelled goal is a deliberate stop, not a blocked path, so a
            # clearing rotation would fight whoever cancelled it.
            self._fail(f"Navigation to '{name}' was cancelled.")
            return
        if wrapped_result.status != GoalStatus.STATUS_SUCCEEDED:
            self._start_recovery(
                f"Navigation to '{name}' ended with status {wrapped_result.status}."
            )
            return

        self.goal_retries = 0
        self.recovery_attempts = 0
        self.sweep_index = 0
        self._commanded_yaw = yaw_from_quaternion(
            self.regions[name]["orientation"]
        )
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

    def _start_recovery(self, detail: str) -> None:
        """Rotate in place, then resend the waypoint so Nav2 replans it."""

        name = self.route[self.current_index]
        self.active_goal = None
        self._last_navigation_failure = detail
        if self.recovery_attempts >= self.recovery_max_retries:
            self._give_up_on_waypoint(
                f"{detail} Recovery exhausted after {self.recovery_attempts} "
                "rotation/replan attempt(s)."
            )
            return
        if not self.recovery_spin_enabled:
            self._give_up_on_waypoint(detail)
            return
        if self.recovery_spin_yaw <= 0.0:
            self._fail("recovery_spin_yaw must be positive")
            return
        if not self.spin_client.wait_for_server(timeout_sec=2.0):
            # A missing recovery server is broken infrastructure, not an
            # unreachable waypoint: skipping cannot repair it.
            self._fail(
                f"{detail} Nav2 {self.recovery_spin_action} recovery server "
                "is unavailable."
            )
            return

        self.recovery_attempts += 1
        # Alternate direction so repeated recoveries do not keep sweeping the
        # same blocked side. A fresh NavigateToPose goal after the turn forces
        # the planner to build a new global path and controller trajectory.
        direction = 1.0 if self.recovery_attempts % 2 else -1.0
        goal = Spin.Goal()
        goal.target_yaw = direction * self.recovery_spin_yaw
        goal.time_allowance = Duration(
            seconds=self.recovery_spin_timeout
        ).to_msg()
        self.state = self.RECOVERING
        self.get_logger().warning(
            f"{detail} Starting obstacle-clearing rotation "
            f"{self.recovery_attempts}/{self.recovery_max_retries} "
            f"({goal.target_yaw:.2f} rad), then replanning '{name}'."
        )
        self._publish_status(
            "recovering",
            f"{name}:rotation {self.recovery_attempts}/{self.recovery_max_retries}",
        )
        future = self.spin_client.send_goal_async(goal)
        future.add_done_callback(self._recovery_goal_response)

    def _recovery_goal_response(self, future) -> None:
        name = self.route[self.current_index]
        try:
            handle = future.result()
        except Exception as error:
            self._fail(f"Could not start rotation recovery for '{name}': {error}")
            return
        if not handle.accepted:
            self._fail(f"Nav2 rejected rotation recovery for '{name}'.")
            return
        self.recovery_goal = handle
        result_future = handle.get_result_async()
        result_future.add_done_callback(self._recovery_result)

    def _recovery_result(self, future) -> None:
        name = self.route[self.current_index]
        try:
            wrapped_result = future.result()
        except Exception as error:
            self.recovery_goal = None
            self._fail(f"Rotation recovery for '{name}' failed: {error}")
            return
        self.recovery_goal = None
        if wrapped_result.status != GoalStatus.STATUS_SUCCEEDED:
            # The clearing rotation itself could not be completed, so this
            # waypoint is treated exactly like a failed replan.
            self._give_up_on_waypoint(
                f"Rotation recovery for '{name}' ended with status "
                f"{wrapped_result.status}; original failure: "
                f"{self._last_navigation_failure}"
            )
            return
        self.get_logger().info(
            f"Obstacle-clearing rotation complete; requesting a fresh path to '{name}'."
        )
        self._publish_status("retrying", name)
        self._send_current_goal()

    def _give_up_on_waypoint(self, detail: str) -> None:
        """Skip an unreachable waypoint, or stop the route when disabled."""

        if not self.skip_unreachable_waypoints:
            self._fail(detail)
            return
        self._skip_current_waypoint(detail)

    def _skip_current_waypoint(self, detail: str) -> None:
        """Continue with the next waypoint after this one proved unreachable.

        The route keeps going until some waypoint can actually be planned and
        reached.  A skipped waypoint publishes ``skipped:<name>`` instead of
        ``observation_complete:<name>``: it was never observed, so scoring must
        not freeze a snapshot at an unvisited pose.
        """

        name = self.route[self.current_index]
        self.skipped_waypoints.append(name)
        self.goal_retries = 0
        self.recovery_attempts = 0
        self.sweep_index = 0
        self.arrived_at = None
        self.active_goal = None
        self.recovery_goal = None
        self._last_navigation_failure = ""
        self.get_logger().warning(
            f"Waypoint '{name}' is unreachable and will be skipped: {detail}"
        )
        self._publish_status("skipped", name)
        self.current_index += 1
        if self.current_index >= len(self.route):
            self._finish_route()
            return
        next_name = self.route[self.current_index]
        self.get_logger().info(
            f"Continuing to next waypoint {self.current_index + 1}/"
            f"{len(self.route)}: '{next_name}'."
        )
        self._send_current_goal()

    def _finish_route(self) -> None:
        """Report the terminal state once the last waypoint is consumed."""

        skipped = self.skipped_waypoints
        if skipped and len(skipped) >= len(self.route):
            message = (
                "No waypoint on the route could be reached; skipped all "
                f"{len(self.route)}: " + ", ".join(skipped)
            )
            self.state = self.ERROR
            self.get_logger().error(message)
            self._publish_status("error", message)
            return
        self.state = self.COMPLETE
        if skipped:
            self.get_logger().warning(
                f"Route finished after skipping {len(skipped)}/"
                f"{len(self.route)} waypoints: " + ", ".join(skipped)
            )
        else:
            self.get_logger().info("All route waypoints completed.")
        self._publish_status("complete", self.route[-1])

    def _complete_dwell(self) -> None:
        """End the current heading's dwell, then sweep on or move on.

        A region with ``extra_orientations`` is one concrete navigation waypoint
        but several observation headings: after each dwell the robot rotates in
        place to the next absolute heading and waits again.  Only when the last
        heading is done does the sequence advance, so a same-(x, y) group never
        becomes a chain of degenerate NavigateToPose goals.
        """
        name = self.route[self.current_index]
        extras = self.regions[name].get("extra_orientations", [])
        self.arrived_at = None
        if self.sweep_index < len(extras):
            # Every heading owns its own observation window, so the scoring node
            # still sees one observation_complete per view.
            self._publish_status("observation_complete", name)
            orientation = extras[self.sweep_index]
            self.sweep_index += 1
            self._start_sweep_rotation(orientation)
            return
        if self.manage_camera:
            self.state = self.DISABLING_CAMERA
            self._set_camera(False, self._camera_disabled)
        else:
            self._advance()

    def _current_yaw(self) -> Optional[float]:
        """Robot yaw in the map frame from TF, or None when TF is not ready."""
        try:
            transform = self.tf_buffer.lookup_transform(
                self.frame_id, "base_link", Time()
            )
        except Exception:  # buffer not filled yet or frame not published
            return None
        rotation = transform.transform.rotation
        return yaw_from_quaternion(
            [rotation.x, rotation.y, rotation.z, rotation.w]
        )

    def _start_sweep_rotation(self, orientation: List[float]) -> None:
        name = self.route[self.current_index]
        total = len(self.regions[name].get("extra_orientations", []))
        target_yaw = yaw_from_quaternion(orientation)
        current_yaw = self._current_yaw()
        if current_yaw is None:
            # TF not ready: fall back to the last commanded heading.
            current_yaw = self._commanded_yaw
        delta = normalize_angle(target_yaw - current_yaw)
        if abs(delta) < 1e-3:
            self._commanded_yaw = target_yaw
            self.arrived_at = self.get_clock().now()
            self.state = self.DWELLING
            return
        if not self.spin_client.wait_for_server(timeout_sec=2.0):
            self._fail(
                f"Cannot rotate '{name}' to sweep heading "
                f"{self.sweep_index}/{total}: {self.recovery_spin_action} "
                "server is unavailable."
            )
            return
        goal = Spin.Goal()
        goal.target_yaw = delta
        goal.time_allowance = Duration(
            seconds=self.sweep_spin_timeout
        ).to_msg()
        self.state = self.ROTATING
        self.get_logger().info(
            f"At '{name}': rotating {math.degrees(delta):+.1f} deg in place to "
            f"sweep heading {self.sweep_index}/{total} "
            f"(absolute yaw {math.degrees(target_yaw):+.1f} deg)."
        )
        self._publish_status(
            "sweeping", f"{name}:heading {self.sweep_index}/{total}"
        )
        future = self.spin_client.send_goal_async(goal)
        future.add_done_callback(self._sweep_goal_response)

    def _sweep_goal_response(self, future) -> None:
        name = self.route[self.current_index]
        try:
            handle = future.result()
        except Exception as error:
            self._fail(f"Could not start sweep rotation at '{name}': {error}")
            return
        if not handle.accepted:
            self._fail(f"Nav2 rejected the sweep rotation at '{name}'.")
            return
        self.sweep_goal = handle
        result_future = handle.get_result_async()
        result_future.add_done_callback(self._sweep_result)

    def _sweep_result(self, future) -> None:
        name = self.route[self.current_index]
        self.sweep_goal = None
        try:
            wrapped_result = future.result()
        except Exception as error:
            self._fail(f"Sweep rotation at '{name}' failed: {error}")
            return
        if wrapped_result.status != GoalStatus.STATUS_SUCCEEDED:
            self._fail(
                f"Sweep rotation at '{name}' ended with status "
                f"{wrapped_result.status}."
            )
            return
        self._commanded_yaw = yaw_from_quaternion(
            self.regions[name]["extra_orientations"][self.sweep_index - 1]
        )
        self.arrived_at = self.get_clock().now()
        self.state = self.DWELLING
        self.get_logger().info(
            f"Sweep rotation at '{name}' complete; observing for "
            f"{self.wait_seconds:.1f} s."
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
            self._finish_route()
        else:
            self.goal_retries = 0
            self.recovery_attempts = 0
            self.sweep_index = 0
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
        self.recovery_goal = None
        self.sweep_goal = None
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
