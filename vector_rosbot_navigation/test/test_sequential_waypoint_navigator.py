import math
from pathlib import Path
from types import SimpleNamespace

import pytest
import rclpy
import yaml
from action_msgs.msg import GoalStatus

from vector_rosbot_navigation.named_navigation_client import NamedNavigationClient
from vector_rosbot_navigation.sequential_waypoint_navigator import (
    SequentialWaypointNavigator,
    load_verified_route,
    nonnegative_wait_seconds,
)


REGIONS_FILE = (
    Path(__file__).parents[2]
    / "vector_rosbot_mapping"
    / "config"
    / "regions.yaml"
)
NAVIGATION_CONFIG = Path(__file__).parents[1] / "config" / "navigation.yaml"
NAV2_CONFIG = Path(__file__).parents[1] / "config" / "nav2_params.yaml"

# The navigation order is defined by REGIONS_FILE, not by a hardcoded route:
# every verified region with navigate != false, in file order.
EXPECTED_ROUTE = [
    "living_room_scantable_1.1",
    "living_room_scantable_2.1",
    "living_room_scantable_2.2",
    "living_room_scantable_3.1",
    "living_room_scantable_3.2",
    "living_room_scantable_3.3",
    "living_room_scantable_4.1",
    "living_room_scantable_4.2",
    "dining_table_approach",
]


def test_regions_file_drives_the_nine_waypoint_route():
    frame_id, regions = load_verified_route(REGIONS_FILE)

    assert frame_id == "map"
    assert list(regions) == EXPECTED_ROUTE
    assert len(regions) == 9


def test_start_marker_is_verified_but_not_navigated():
    _frame_id, regions = load_verified_route(REGIONS_FILE)

    assert "start" not in regions


def test_unverified_waypoint_is_rejected(tmp_path):
    regions_file = tmp_path / "regions.yaml"
    regions_file.write_text(
        """frame_id: map
regions:
  disabled:
    position: [0.0, 0.0, 0.0]
    orientation: [0.0, 0.0, 0.0, 1.0]
    verified: false
""",
        encoding="utf-8",
    )

    with pytest.raises(ValueError, match="not enabled"):
        load_verified_route(regions_file, ["disabled"])


def test_two_second_dwell_is_not_clamped_to_old_five_second_minimum():
    config = yaml.safe_load(NAVIGATION_CONFIG.read_text(encoding="utf-8"))
    wait_seconds = config["sequential_waypoint_navigator"]["ros__parameters"][
        "wait_seconds"
    ]

    assert wait_seconds == 2.0
    assert nonnegative_wait_seconds(wait_seconds) == 2.0


def test_advance_publishes_observation_complete_before_next_goal():
    rclpy.init()
    node = SequentialWaypointNavigator()
    published = []
    node._publish_status = lambda outcome, detail: published.append((outcome, detail))
    node._send_current_goal = lambda: None
    node.current_index = node.route.index("living_room_scantable_4.2")

    try:
        node._advance()
        assert published == [
            ("observation_complete", "living_room_scantable_4.2")
        ]
        assert node.route[node.current_index] == "dining_table_approach"
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_rotation_shim_turns_to_paths_that_start_behind_robot():
    config = yaml.safe_load(NAV2_CONFIG.read_text(encoding="utf-8"))
    controller = config["controller_server"]["ros__parameters"]["FollowPath"]

    assert controller["plugin"] == (
        "nav2_rotation_shim_controller::RotationShimController"
    )
    assert controller["primary_controller"] == "dwb_core::DWBLocalPlanner"
    assert controller["angular_disengage_threshold"] < controller[
        "angular_dist_threshold"
    ]
    assert controller["rotate_to_heading_angular_vel"] <= controller[
        "max_vel_theta"
    ]


class ImmediateFuture:
    """Minimal rclpy future whose callbacks run as soon as they are attached."""

    def __init__(self, value=None):
        self._value = value

    def result(self):
        return self._value

    def add_done_callback(self, callback):
        callback(self)


class DeferredFuture:
    """Future that never settles, for assertions before a result arrives."""

    def result(self):
        raise AssertionError("result requested before the goal finished")

    def add_done_callback(self, callback):
        del callback


class FakeGoalHandle:
    def __init__(
        self,
        status=GoalStatus.STATUS_SUCCEEDED,
        accepted=True,
        settle=True,
    ):
        self.accepted = accepted
        self.status = status
        self.cancelled = False
        self._settle = settle

    def get_result_async(self):
        if not self._settle:
            return DeferredFuture()
        return ImmediateFuture(SimpleNamespace(status=self.status))

    def cancel_goal_async(self):
        self.cancelled = True
        return ImmediateFuture(None)


class RecoveryHarness:
    """Drive the navigator recovery state machine without a Nav2 graph."""

    def __init__(self):
        rclpy.init()
        self.node = SequentialWaypointNavigator()
        self.spins = []
        self.resends = []
        self.statuses = []
        self.spin_status = GoalStatus.STATUS_SUCCEEDED
        self.spin_accepted = True
        self.spin_server_ready = True
        self.node.spin_client.wait_for_server = self._wait_for_spin
        self.node.spin_client.send_goal_async = self._send_spin
        self.node._send_current_goal = self._resend
        self.node._publish_status = self._publish_status

    def _wait_for_spin(self, timeout_sec):
        del timeout_sec
        return self.spin_server_ready

    def _send_spin(self, goal):
        self.spins.append(goal)
        return ImmediateFuture(
            FakeGoalHandle(self.spin_status, accepted=self.spin_accepted)
        )

    def _resend(self):
        self.resends.append(self.node.route[self.node.current_index])

    def _publish_status(self, outcome, detail):
        self.statuses.append((outcome, detail))

    def fail(self, status=GoalStatus.STATUS_ABORTED):
        self.node._result(ImmediateFuture(SimpleNamespace(status=status)))

    def close(self):
        self.node.destroy_node()
        rclpy.shutdown()


def test_failed_navigation_spins_then_resends_the_same_waypoint():
    harness = RecoveryHarness()
    try:
        harness.node.state = harness.node.NAVIGATING
        harness.fail()

        assert [goal.target_yaw for goal in harness.spins] == pytest.approx(
            [3.141592653589793]
        )
        assert harness.resends == [harness.node.route[0]]
        assert harness.node.recovery_attempts == 1
        assert harness.node.state == harness.node.RECOVERING
        waypoint = harness.node.route[0]
        assert ("recovering", f"{waypoint}:rotation 1/3") in harness.statuses
        assert harness.statuses[-1] == ("retrying", waypoint)
    finally:
        harness.close()


def test_repeated_failures_alternate_rotation_and_stop_at_the_limit():
    harness = RecoveryHarness()
    try:
        harness.node.state = harness.node.NAVIGATING
        for unused in range(3):
            harness.fail()

        assert [goal.target_yaw for goal in harness.spins] == pytest.approx(
            [math.pi, -math.pi, math.pi]
        )
        assert harness.node.recovery_attempts == 3
        assert harness.node.state == harness.node.RECOVERING

        # A fourth failure must be refused instead of spinning again.
        harness.fail()
        assert len(harness.spins) == 3
        assert harness.node.state == harness.node.ERROR
        outcome, detail = harness.statuses[-1]
        assert outcome == "error"
        assert "Recovery exhausted after 3 rotation/replan attempts" in detail
    finally:
        harness.close()


def test_rejection_retries_do_not_consume_the_rotation_budget():
    """Nav2 rejections while activating are bounded by their own counter."""

    harness = RecoveryHarness()
    try:
        node = harness.node
        node.goal_retries = node.maximum_goal_retries
        node.state = node.NAVIGATING

        harness.fail()

        assert node.recovery_attempts == 1
        assert node.state == node.RECOVERING
        assert len(harness.spins) == 1
    finally:
        harness.close()


def test_accepted_goal_resets_the_rejection_retry_counter():
    harness = RecoveryHarness()
    try:
        node = harness.node
        node.goal_retries = 2
        node._goal_response(
            ImmediateFuture(FakeGoalHandle(settle=False))
        )

        assert node.goal_retries == 0
        assert node.state == node.NAVIGATING
    finally:
        harness.close()


def test_missing_rotation_server_fails_without_spinning():
    harness = RecoveryHarness()
    harness.spin_server_ready = False
    try:
        harness.node.state = harness.node.NAVIGATING
        harness.fail()

        assert harness.spins == []
        assert harness.node.recovery_attempts == 0
        assert harness.node.state == harness.node.ERROR
        assert "recovery server is unavailable" in harness.statuses[-1][1]
    finally:
        harness.close()


def test_cancelled_navigation_is_not_recovered():
    harness = RecoveryHarness()
    try:
        harness.node.state = harness.node.NAVIGATING
        harness.fail(GoalStatus.STATUS_CANCELED)

        assert harness.spins == []
        assert harness.resends == []
        assert harness.node.state == harness.node.ERROR
        assert "was cancelled" in harness.statuses[-1][1]
    finally:
        harness.close()


def test_successful_waypoint_clears_the_recovery_budget():
    harness = RecoveryHarness()
    try:
        node = harness.node
        node.state = node.NAVIGATING
        harness.fail()
        assert node.recovery_attempts == 1

        node._result(
            ImmediateFuture(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED))
        )

        assert node.recovery_attempts == 0
        assert harness.statuses[-1] == ("arrived", harness.node.route[0])
    finally:
        harness.close()


def test_cancelled_client_goal_does_not_start_recovery():
    rclpy.init()
    node = NamedNavigationClient()
    statuses = []
    spins = []
    node._publish_status = lambda outcome, region: statuses.append(
        (outcome, region)
    )
    node.spin_client.send_goal_async = lambda goal: spins.append(goal)
    region = "living_room_scantable_1.1"
    node._pending_region = region
    node._pending_goal = object()

    try:
        node._result(
            ImmediateFuture(SimpleNamespace(status=GoalStatus.STATUS_CANCELED))
        )

        assert spins == []
        assert node._pending_goal is None
        assert statuses == [("cancelled", region)]
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_successful_recovery_does_not_replan_after_a_cancel():
    """A spin that wins the race against the cancel must not restart the trip."""

    rclpy.init()
    node = NamedNavigationClient()
    resends = []
    node._send_pending_goal = lambda: resends.append(True)
    node._pending_goal = object()
    node._cancel_requested = True

    try:
        node._recovery_result(
            ImmediateFuture(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED))
        )

        assert resends == []
        assert node._pending_goal is None
        assert node._cancel_requested is False
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_cancelled_client_goal_does_not_report_failure_after_cancel_service():
    rclpy.init()
    node = NamedNavigationClient()
    statuses = []
    node._publish_status = lambda outcome, region: statuses.append(
        (outcome, region)
    )
    node._pending_region = "living_room_scantable_1.1"
    handle = FakeGoalHandle(settle=False)
    node.active_goal = handle
    request = SimpleNamespace()
    response = SimpleNamespace(success=False, message="")

    try:
        node._cancel(request, response)
        assert response.success
        assert handle.cancelled
        assert statuses == [("cancelled", "living_room_scantable_1.1")]

        node.active_goal = None
        node._result(
            ImmediateFuture(SimpleNamespace(status=GoalStatus.STATUS_CANCELED))
        )

        # The cancel service already reported the outcome; a trailing
        # "failed" would make the orchestrator retry a deliberate stop.
        assert statuses == [("cancelled", "living_room_scantable_1.1")]
    finally:
        node.destroy_node()
        rclpy.shutdown()
