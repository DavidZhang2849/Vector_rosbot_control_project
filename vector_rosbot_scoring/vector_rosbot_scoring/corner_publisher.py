"""Publish manually calibrated living-room corners in the map frame.

The values come from a team map calibration file. This node never reads a
Gazebo world/SDF or object poses. Re-publishing keeps the existing volatile
answer-writer subscription robust to node startup order.
"""

import math
from pathlib import Path
from typing import Dict, Tuple

import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from vector_rosbot_interfaces.msg import CornerObservation, CornerObservationArray


REQUIRED_CORNERS = ("C_0", "C_1", "C_2", "C_3")


def load_corner_file(path: Path) -> Tuple[str, Dict[str, Tuple[float, float]]]:
    try:
        document = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    except (OSError, UnicodeError, yaml.YAMLError) as error:
        raise ValueError(f"Cannot load corner file {path}: {error}") from error

    if set(document) != {"frame_id", "corners"}:
        raise ValueError("Corner file must contain exactly frame_id and corners")
    frame_id = str(document["frame_id"]).strip().lstrip("/")
    if frame_id != "map":
        raise ValueError("Scoring corners must be expressed in the map frame")

    values = document["corners"]
    if not isinstance(values, dict) or set(values) != set(REQUIRED_CORNERS):
        raise ValueError("Corner file must contain exactly C_0, C_1, C_2 and C_3")

    corners: Dict[str, Tuple[float, float]] = {}
    for name in REQUIRED_CORNERS:
        point = values[name]
        if not isinstance(point, dict) or set(point) != {"x", "y"}:
            raise ValueError(f"{name} must contain exactly numeric x and y")
        if any(isinstance(point[axis], bool) for axis in ("x", "y")):
            raise ValueError(f"{name} x and y must be numbers, not booleans")
        try:
            x = float(point["x"])
            y = float(point["y"])
        except (TypeError, ValueError) as error:
            raise ValueError(f"{name} x and y must be numbers") from error
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError(f"{name} x and y must be finite")
        corners[name] = (x, y)
    return frame_id, corners


class CornerPublisher(Node):
    def __init__(self) -> None:
        super().__init__("scoring_corner_publisher")
        self.declare_parameter("corners_file", "")
        self.declare_parameter("topic", "/vector/perception/corner_observations")
        self.declare_parameter("publish_period", 1.0)

        path = Path(str(self.get_parameter("corners_file").value)).expanduser()
        if not path.is_file():
            raise RuntimeError(
                "corners_file must name an existing calibration YAML file"
            )
        self.frame_id, self.corners = load_corner_file(path)
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.publisher = self.create_publisher(
            CornerObservationArray,
            str(self.get_parameter("topic").value),
            qos,
        )
        period = max(0.2, float(self.get_parameter("publish_period").value))
        self.timer = self.create_timer(period, self._publish)
        self._publish()
        self.get_logger().info(
            f"Publishing calibrated {self.frame_id}-frame scoring corners from {path}"
        )

    def _publish(self) -> None:
        stamp = self.get_clock().now().to_msg()
        message = CornerObservationArray()
        message.header.stamp = stamp
        message.header.frame_id = self.frame_id
        for name in REQUIRED_CORNERS:
            observation = CornerObservation()
            observation.name = name
            observation.point.x = self.corners[name][0]
            observation.point.y = self.corners[name][1]
            observation.point.z = 0.0
            message.corners.append(observation)
        self.publisher.publish(message)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CornerPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
