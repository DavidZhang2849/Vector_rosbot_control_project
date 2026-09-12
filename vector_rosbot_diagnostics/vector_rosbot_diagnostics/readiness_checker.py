"""Report missing ROS topics and TF links before starting the competition."""

from typing import List, Tuple

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener


class ReadinessChecker(Node):
    def __init__(self) -> None:
        super().__init__("readiness_checker")
        self.declare_parameter(
            "required_topics",
            ["/tf", "/odometry/wheels", "/scan", "/camera/color/image_raw"],
        )
        self.declare_parameter(
            "required_transforms",
            ["map->base_link", "base_link->end_effector_link"],
        )
        self.declare_parameter("check_period", 5.0)

        self.required_topics = list(
            self.get_parameter("required_topics").value
        )
        transform_specs = list(
            self.get_parameter("required_transforms").value
        )
        self.required_transforms = self._parse_transforms(transform_specs)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.publisher = self.create_publisher(
            DiagnosticArray, "/vector/diagnostics", 10
        )
        self.service = self.create_service(
            Trigger, "/vector/diagnostics/check_now", self._check_service
        )
        period = max(0.5, float(self.get_parameter("check_period").value))
        self.timer = self.create_timer(period, self._periodic_check)

    def _parse_transforms(self, specs: List[str]) -> List[Tuple[str, str]]:
        parsed = []
        for spec in specs:
            parts = spec.split("->", maxsplit=1)
            if len(parts) != 2 or not all(part.strip() for part in parts):
                self.get_logger().error(
                    f"Ignoring invalid transform specification: {spec!r}"
                )
                continue
            parsed.append((parts[0].strip(), parts[1].strip()))
        return parsed

    def _evaluate(self):
        available_topics = {
            name for name, _types in self.get_topic_names_and_types()
        }
        missing_topics = [
            topic for topic in self.required_topics if topic not in available_topics
        ]

        missing_transforms = []
        for parent, child in self.required_transforms:
            if not self.tf_buffer.can_transform(
                parent, child, Time(), timeout=Duration(seconds=0.05)
            ):
                missing_transforms.append(f"{parent}->{child}")

        return missing_topics, missing_transforms

    def _periodic_check(self) -> None:
        missing_topics, missing_transforms = self._evaluate()
        status = DiagnosticStatus()
        status.name = "vector_rosbot/readiness"
        status.hardware_id = "simulation_or_robot"
        status.level = (
            DiagnosticStatus.OK
            if not missing_topics and not missing_transforms
            else DiagnosticStatus.WARN
        )
        status.message = (
            "Ready"
            if status.level == DiagnosticStatus.OK
            else "Required interfaces are still missing"
        )
        status.values = [
            KeyValue(
                key="missing_topics",
                value=", ".join(missing_topics) or "none",
            ),
            KeyValue(
                key="missing_transforms",
                value=", ".join(missing_transforms) or "none",
            ),
        ]

        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        array.status = [status]
        self.publisher.publish(array)

        if status.level != DiagnosticStatus.OK:
            self.get_logger().warning(
                f"Not ready; topics={missing_topics or 'OK'}, "
                f"TF={missing_transforms or 'OK'}"
            )

    def _check_service(self, request, response):
        del request
        missing_topics, missing_transforms = self._evaluate()
        response.success = not missing_topics and not missing_transforms
        response.message = (
            "All configured checks passed."
            if response.success
            else (
                f"Missing topics: {missing_topics or 'none'}; "
                f"missing TF: {missing_transforms or 'none'}"
            )
        )
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ReadinessChecker()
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
