"""Release one automatic answer after the inspection route completes."""

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Header, String
from vector_rosbot_interfaces.msg import CompetitionStatus
from vector_rosbot_interfaces.srv import SetTaskTargets


class AnswerTrigger(Node):
    def __init__(self) -> None:
        super().__init__("answer_trigger")
        self.declare_parameter("target_classes", [""])
        self.declare_parameter("status_topic", "/vector/competition/status")
        self.declare_parameter(
            "sequence_status_topic", "/vector/navigation/sequence_status"
        )
        self.declare_parameter(
            "set_targets_service", "/vector/perception/set_targets"
        )
        self.declare_parameter("fallback_seconds", 0.0)
        self.declare_parameter("publish_period", 1.0)
        self.declare_parameter("release_delay_seconds", 12.0)

        self.classes = list(
            dict.fromkeys(
                "_".join(str(name).strip().lower().split())
                for name in self.get_parameter("target_classes").value
                if str(name).strip()
            )
        )
        if not self.classes:
            raise RuntimeError("target_classes must contain at least one class")

        self._done = False
        self._release_at = None
        self._synced = False
        self._started = self.get_clock().now()
        self._release_delay = max(
            0.0, float(self.get_parameter("release_delay_seconds").value)
        )

        self.publisher = self.create_publisher(
            CompetitionStatus, str(self.get_parameter("status_topic").value), 10
        )
        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            String,
            str(self.get_parameter("sequence_status_topic").value),
            self._on_sequence_status,
            status_qos,
        )
        self.client = self.create_client(
            SetTaskTargets,
            str(self.get_parameter("set_targets_service").value),
        )
        period = max(0.2, float(self.get_parameter("publish_period").value))
        self.create_timer(period, self._tick)
        fallback = float(self.get_parameter("fallback_seconds").value)
        if fallback > 0.0:
            self.create_timer(fallback, self._fallback_done)
        self.get_logger().info(
            "Answer trigger armed for " + ", ".join(self.classes)
        )

    def _fallback_done(self) -> None:
        if not self._done:
            self.get_logger().warning(
                "Route did not report completion; releasing the answer now"
            )
            self._done = True

    def _on_sequence_status(self, message: String) -> None:
        outcome = message.data.split(":", 1)[0].strip().lower()
        if outcome in ("complete", "completed", "done") and self._release_at is None:
            self._release_at = (
                self.get_clock().now().nanoseconds / 1e9 + self._release_delay
            )
            self.get_logger().info(
                f"Route complete; releasing answer in {self._release_delay:.1f} s"
            )

    def _sync_targets(self) -> None:
        if self._synced or not self.client.service_is_ready():
            return
        request = SetTaskTargets.Request()
        request.target_classes = self.classes
        future = self.client.call_async(request)
        future.add_done_callback(self._on_targets)
        self._synced = True

    def _on_targets(self, future) -> None:
        try:
            response = future.result()
        except Exception as error:  # noqa: BLE001 - ROS future failures are logged
            self.get_logger().warning(f"set_targets failed: {error}")
            self._synced = False
            return
        if not response.accepted:
            self.get_logger().warning(f"set_targets rejected: {response.message}")
            self._synced = False

    def _tick(self) -> None:
        self._sync_targets()
        now = self.get_clock().now()
        if (
            self._release_at is not None
            and not self._done
            and now.nanoseconds / 1e9 >= self._release_at
        ):
            self._done = True

        message = CompetitionStatus()
        message.header = Header()
        message.header.stamp = now.to_msg()
        message.header.frame_id = "map"
        if self._done:
            message.state = CompetitionStatus.REPORTING
            message.state_name = "REPORTING"
            message.detail = "Route finished; answer released."
        else:
            message.state = CompetitionStatus.SCANNING_AND_COUNTING
            message.state_name = "SCANNING_AND_COUNTING"
            message.detail = "Waypoint inspection in progress."
        message.elapsed_sec = float((now - self._started).nanoseconds / 1e9)
        message.target_classes = list(self.classes)
        self.publisher.publish(message)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AnswerTrigger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
