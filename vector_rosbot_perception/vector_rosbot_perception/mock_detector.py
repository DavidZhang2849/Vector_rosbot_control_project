"""Publish deterministic 3D detections for integration tests without a camera."""

from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from vector_rosbot_interfaces.msg import DetectedObject, DetectedObjectArray


class MockDetector(Node):
    def __init__(self) -> None:
        super().__init__("mock_detector")
        self.declare_parameter("enabled", False)
        self.declare_parameter("detections_file", "")
        self.declare_parameter(
            "output_topic", "/vector/perception/detections_3d"
        )
        self.declare_parameter("publish_period", 0.0)

        self.enabled = bool(self.get_parameter("enabled").value)
        configured_path = str(self.get_parameter("detections_file").value)
        if configured_path:
            self.path = Path(configured_path)
        else:
            self.path = (
                Path(get_package_share_directory("vector_rosbot_perception"))
                / "config"
                / "mock_detections.yaml"
            )

        output_topic = str(self.get_parameter("output_topic").value)
        period = float(self.get_parameter("publish_period").value)
        self.publisher = self.create_publisher(
            DetectedObjectArray, output_topic, 10
        )
        self.publish_period = period
        self.has_published = False
        self.timer = self.create_timer(period if period > 0.0 else 1.0, self._tick)

        if not self.enabled:
            self.get_logger().info("Mock detector disabled.")

    def _tick(self) -> None:
        if not self.enabled or (self.has_published and self.publish_period <= 0.0):
            return

        try:
            data = yaml.safe_load(self.path.read_text(encoding="utf-8")) or {}
        except (OSError, yaml.YAMLError) as error:
            self.get_logger().error(f"Cannot read mock detections: {error}")
            self.timer.cancel()
            return

        array = DetectedObjectArray()
        array.header.frame_id = str(data.get("frame_id", "map"))
        array.header.stamp = self.get_clock().now().to_msg()

        for item in data.get("objects", []):
            position = item.get("position", [0.0, 0.0, 0.0])
            detected = DetectedObject()
            detected.tracking_id = str(item.get("tracking_id", ""))
            detected.class_name = str(item.get("class_name", "unknown"))
            detected.confidence = float(item.get("confidence", 1.0))
            detected.pose.position.x = float(position[0])
            detected.pose.position.y = float(position[1])
            detected.pose.position.z = float(position[2])
            detected.pose.orientation.w = 1.0
            detected.size.x = float(item.get("size", [0.08, 0.08, 0.15])[0])
            detected.size.y = float(item.get("size", [0.08, 0.08, 0.15])[1])
            detected.size.z = float(item.get("size", [0.08, 0.08, 0.15])[2])
            array.objects.append(detected)

        self.publisher.publish(array)
        self.has_published = True
        self.get_logger().info(f"Published {len(array.objects)} mock detections.")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MockDetector()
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
