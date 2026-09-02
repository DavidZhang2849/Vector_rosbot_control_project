"""A visible, testable skeleton for the complete autonomous competition flow."""

from typing import Dict, List

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from vector_rosbot_interfaces.msg import (
    CompetitionStatus,
    ObjectCountArray,
)
from vector_rosbot_interfaces.srv import SetTaskTargets


STATE_NAMES = {
    CompetitionStatus.WAITING_FOR_TARGETS: "WAITING_FOR_TARGETS",
    CompetitionStatus.READY: "READY",
    CompetitionStatus.NAVIGATING_TO_LIVING_ROOM: "NAVIGATING_TO_LIVING_ROOM",
    CompetitionStatus.SCANNING_AND_COUNTING: "SCANNING_AND_COUNTING",
    CompetitionStatus.REPORTING: "REPORTING",
    CompetitionStatus.NAVIGATING_TO_TABLE: "NAVIGATING_TO_TABLE",
    CompetitionStatus.SELECTING_GRASP_TARGET: "SELECTING_GRASP_TARGET",
    CompetitionStatus.PICKING_AND_PLACING: "PICKING_AND_PLACING",
    CompetitionStatus.DONE: "DONE",
    CompetitionStatus.ERROR: "ERROR",
}


def normalize_targets(targets) -> List[str]:
    normalized = ["_".join(str(name).strip().lower().split()) for name in targets]
    return list(dict.fromkeys(name for name in normalized if name))


class CompetitionManager(Node):
    def __init__(self) -> None:
        super().__init__("competition_manager")
        self.declare_parameter("dry_run", True)
        self.declare_parameter("auto_start", False)
        self.declare_parameter("run_manipulation_stage", False)
        # Keep the parameter typed as string[] even when no targets are set.
        self.declare_parameter("target_classes", [""])
        self.declare_parameter("mock_stage_duration", 1.0)
        self.declare_parameter("deadline_seconds", 480.0)

        self.dry_run = bool(self.get_parameter("dry_run").value)
        self.auto_start = bool(self.get_parameter("auto_start").value)
        self.run_manipulation = bool(
            self.get_parameter("run_manipulation_stage").value
        )
        self.stage_duration = max(
            0.1, float(self.get_parameter("mock_stage_duration").value)
        )
        self.deadline_seconds = float(
            self.get_parameter("deadline_seconds").value
        )
        self.targets = normalize_targets(
            self.get_parameter("target_classes").value
        )
        self.latest_counts: Dict[str, int] = {}

        initial_state = (
            CompetitionStatus.READY
            if len(self.targets) == 3
            else CompetitionStatus.WAITING_FOR_TARGETS
        )
        self.state = initial_state
        self.detail = "Initialization complete."
        self.node_started_at = self.get_clock().now()
        self.started_at = None
        self.state_entered_at = self.get_clock().now()
        self.targets_locked = False
        self.perception_targets_synced = False
        self.auto_start_used = False
        self.real_mode_notice_printed = False

        self.status_publisher = self.create_publisher(
            CompetitionStatus, "/vector/competition/status", 10
        )
        self.count_subscription = self.create_subscription(
            ObjectCountArray,
            "/vector/perception/counts",
            self._on_counts,
            10,
        )
        self.target_service = self.create_service(
            SetTaskTargets,
            "/vector/competition/set_targets",
            self._set_targets,
        )
        self.start_service = self.create_service(
            Trigger, "/vector/competition/start", self._start
        )
        self.reset_service = self.create_service(
            Trigger, "/vector/competition/reset", self._reset
        )
        self.perception_target_client = self.create_client(
            SetTaskTargets, "/vector/perception/set_targets"
        )
        self.timer = self.create_timer(0.2, self._tick)

        mode = "DRY-RUN" if self.dry_run else "INTEGRATION"
        self.get_logger().warning(
            f"Competition manager started in {mode} mode; state={STATE_NAMES[self.state]}."
        )

    def _set_targets(self, request, response):
        if self.targets_locked:
            response.accepted = False
            response.message = "Targets are locked after the competition starts."
            return response

        targets = normalize_targets(request.target_classes)
        if len(targets) != 3:
            response.accepted = False
            response.message = "Exactly three distinct non-empty classes are required."
            return response

        self.targets = targets
        self.perception_targets_synced = False
        self._set_state(CompetitionStatus.READY, "Three target classes accepted.")
        self._forward_targets_to_perception()
        response.accepted = True
        response.message = f"Ready with targets: {', '.join(self.targets)}"
        return response

    def _start(self, request, response):
        del request
        if len(self.targets) != 3:
            response.success = False
            response.message = "Set exactly three targets before start."
            return response
        if self.targets_locked:
            response.success = False
            response.message = "Competition already started."
            return response

        self._begin()
        response.success = True
        response.message = "Autonomous sequence started; targets are now locked."
        return response

    def _reset(self, request, response):
        del request
        self.targets = []
        self.latest_counts.clear()
        self.targets_locked = False
        self.perception_targets_synced = False
        self.started_at = None
        self.auto_start_used = False
        self._set_state(
            CompetitionStatus.WAITING_FOR_TARGETS,
            "Reset complete; waiting for three targets.",
        )
        response.success = True
        response.message = "Manager reset."
        return response

    def _begin(self) -> None:
        self.targets_locked = True
        self.started_at = self.get_clock().now()
        self._forward_targets_to_perception()
        self._set_state(
            CompetitionStatus.NAVIGATING_TO_LIVING_ROOM,
            "TODO: send NavigateToRegion(living_room_scan).",
        )

    def _forward_targets_to_perception(self) -> None:
        if not self.perception_target_client.service_is_ready():
            self.get_logger().warning(
                "Perception target service is not ready; retry or start perception first."
            )
            return
        request = SetTaskTargets.Request()
        request.target_classes = self.targets
        self.perception_target_client.call_async(request)
        self.perception_targets_synced = True

    def _on_counts(self, message: ObjectCountArray) -> None:
        self.latest_counts = {
            item.class_name: int(item.count) for item in message.counts
        }

    def _tick(self) -> None:
        if len(self.targets) == 3 and not self.perception_targets_synced:
            self._forward_targets_to_perception()

        if (
            self.auto_start
            and not self.auto_start_used
            and self.state == CompetitionStatus.READY
        ):
            wait_time = (
                self.get_clock().now() - self.node_started_at
            ).nanoseconds / 1e9
            if wait_time >= 1.0:
                self.auto_start_used = True
                self._begin()

        if self.started_at is not None and self.state not in (
            CompetitionStatus.DONE,
            CompetitionStatus.ERROR,
        ):
            elapsed = (
                self.get_clock().now() - self.started_at
            ).nanoseconds / 1e9
            if elapsed > self.deadline_seconds:
                self._set_state(
                    CompetitionStatus.ERROR,
                    "Global 8-minute deadline exceeded.",
                )

        if self.targets_locked and not self.dry_run:
            if not self.real_mode_notice_printed:
                self.get_logger().warning(
                    "Integration mode waits for real Nav2, scan, and PickPlace "
                    "action-result callbacks. Add those clients next."
                )
                self.real_mode_notice_printed = True
        elif self.targets_locked and self.dry_run:
            self._advance_dry_run_if_ready()

        self._publish_status()

    def _advance_dry_run_if_ready(self) -> None:
        state_age = (
            self.get_clock().now() - self.state_entered_at
        ).nanoseconds / 1e9
        if state_age < self.stage_duration:
            return

        transitions = {
            CompetitionStatus.NAVIGATING_TO_LIVING_ROOM:
                CompetitionStatus.SCANNING_AND_COUNTING,
            CompetitionStatus.SCANNING_AND_COUNTING:
                CompetitionStatus.REPORTING,
            CompetitionStatus.NAVIGATING_TO_TABLE:
                CompetitionStatus.SELECTING_GRASP_TARGET,
            CompetitionStatus.SELECTING_GRASP_TARGET:
                CompetitionStatus.PICKING_AND_PLACING,
            CompetitionStatus.PICKING_AND_PLACING:
                CompetitionStatus.DONE,
        }

        if self.state == CompetitionStatus.REPORTING:
            printable = ", ".join(
                f"{name}: {self.latest_counts.get(name, 0)}"
                for name in self.targets
            )
            self.get_logger().info(f"FINAL COUNT (dry-run) {printable}")
            next_state = (
                CompetitionStatus.NAVIGATING_TO_TABLE
                if self.run_manipulation
                else CompetitionStatus.DONE
            )
            self._set_state(next_state, "Dry-run result reporting complete.")
            return

        next_state = transitions.get(self.state)
        if next_state is not None:
            self._set_state(next_state, "Dry-run transition; no robot was commanded.")

    def _set_state(self, state: int, detail: str) -> None:
        self.state = state
        self.detail = detail
        self.state_entered_at = self.get_clock().now()
        self.get_logger().info(f"STATE -> {STATE_NAMES[state]}: {detail}")

    def _publish_status(self) -> None:
        message = CompetitionStatus()
        message.header.stamp = self.get_clock().now().to_msg()
        message.state = self.state
        message.state_name = STATE_NAMES[self.state]
        message.detail = self.detail
        message.target_classes = self.targets
        if self.started_at is not None:
            message.elapsed_sec = float(
                (self.get_clock().now() - self.started_at).nanoseconds / 1e9
            )
        self.status_publisher.publish(message)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CompetitionManager()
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
