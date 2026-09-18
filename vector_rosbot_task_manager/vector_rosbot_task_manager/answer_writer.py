"""Write a scorer-compatible answer using only live perception and TF outputs.

This node intentionally has no Gazebo/world/SDF dependency.  It stays disabled
until a competition launch explicitly enables it, and it refuses to overwrite a
submission that already exists.
"""

import json
import math
from pathlib import Path
from typing import Dict, Iterable, Mapping, Sequence, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from vector_rosbot_interfaces.msg import (
    CompetitionStatus,
    CornerObservationArray,
    DetectedObjectArray,
)


REQUIRED_CORNERS = ("C_0", "C_1", "C_2", "C_3")


def normalize_class_name(value: str) -> str:
    return "_".join(str(value).strip().lower().split())


def _finite_xy(x: float, y: float, description: str) -> Dict[str, float]:
    x_value = float(x)
    y_value = float(y)
    if not (math.isfinite(x_value) and math.isfinite(y_value)):
        raise ValueError(f"{description} has a non-finite x or y coordinate.")
    return {"x": x_value, "y": y_value}


def build_answer_document(
    target_classes: Sequence[str],
    objects: Iterable[Tuple[str, float, float]],
    corners: Mapping[str, Tuple[float, float]],
    map_aligned_to_gazebo: bool,
) -> Dict:
    """Build the exact JSON schema required by the scorer.

    ``objects`` and ``corners`` must come from ROS perception/localization
    messages.  The function deliberately contains no scenario-specific data.
    """
    targets = list(
        dict.fromkeys(
            normalize_class_name(target) for target in target_classes
            if normalize_class_name(target)
        )
    )
    if not targets:
        raise ValueError("Cannot write an answer before referee targets arrive.")

    document = {"objects": {target: [] for target in targets}}
    for class_name, x, y in objects:
        normalized = normalize_class_name(class_name)
        if normalized not in document["objects"]:
            continue
        document["objects"][normalized].append(
            _finite_xy(x, y, f"object '{normalized}'")
        )

    if not map_aligned_to_gazebo:
        if set(corners) != set(REQUIRED_CORNERS):
            missing = sorted(set(REQUIRED_CORNERS) - set(corners))
            unexpected = sorted(set(corners) - set(REQUIRED_CORNERS))
            details = []
            if missing:
                details.append(f"missing {', '.join(missing)}")
            if unexpected:
                details.append(f"unexpected {', '.join(unexpected)}")
            raise ValueError("Invalid corner observations: " + "; ".join(details))
        document = {
            "corners": {
                name: _finite_xy(*corners[name], f"corner '{name}'")
                for name in REQUIRED_CORNERS
            },
            "objects": document["objects"],
        }

    # Catch accidental NaN/Infinity before a file is ever created.
    json.dumps(document, allow_nan=False)
    return document


class AnswerWriter(Node):
    def __init__(self) -> None:
        super().__init__("answer_writer")
        self.declare_parameter("write_enabled", False)
        self.declare_parameter("group_number", 0)
        self.declare_parameter("output_directory", "")
        self.declare_parameter("map_aligned_to_gazebo", False)
        self.declare_parameter("status_topic", "/vector/competition/status")
        self.declare_parameter("objects_topic", "/vector/perception/stable_objects")
        self.declare_parameter(
            "corners_topic", "/vector/perception/corner_observations"
        )

        self.write_enabled = bool(self.get_parameter("write_enabled").value)
        self.group_number = int(self.get_parameter("group_number").value)
        self.output_directory = str(
            self.get_parameter("output_directory").value
        ).strip()
        self.map_aligned_to_gazebo = bool(
            self.get_parameter("map_aligned_to_gazebo").value
        )
        self.targets = []
        self.current_state = CompetitionStatus.WAITING_FOR_TARGETS
        self.stable_objects = []
        self.received_stable_objects = False
        self.corners: Dict[str, Tuple[float, float]] = {}
        self._written = False
        self._last_blocker = ""

        self.create_subscription(
            CompetitionStatus,
            str(self.get_parameter("status_topic").value),
            self._on_status,
            10,
        )
        stable_objects_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            DetectedObjectArray,
            str(self.get_parameter("objects_topic").value),
            self._on_stable_objects,
            stable_objects_qos,
        )
        self.create_subscription(
            CornerObservationArray,
            str(self.get_parameter("corners_topic").value),
            self._on_corners,
            10,
        )
        self.get_logger().info(
            "Answer writer is "
            + ("enabled." if self.write_enabled else "disabled (safe default).")
        )

    def _on_status(self, message: CompetitionStatus) -> None:
        targets = list(
            dict.fromkeys(
                normalize_class_name(name)
                for name in message.target_classes
                if normalize_class_name(name)
            )
        )
        if targets != self.targets:
            self.targets = targets
            self._written = False
            self._last_blocker = ""
        self.current_state = message.state
        self._try_write()

    def _on_stable_objects(self, message: DetectedObjectArray) -> None:
        if message.header.frame_id.lstrip("/") != "map":
            self._block(
                "Stable objects must be published in the map frame; ignoring "
                f"'{message.header.frame_id}'."
            )
            return
        self.stable_objects = [
            (
                detected.class_name,
                detected.pose.position.x,
                detected.pose.position.y,
            )
            for detected in message.objects
        ]
        self.received_stable_objects = True
        self._try_write()

    def _on_corners(self, message: CornerObservationArray) -> None:
        if message.header.frame_id.lstrip("/") != "map":
            self._block(
                "Corner observations must be published in the map frame; "
                f"ignoring '{message.header.frame_id}'."
            )
            return
        self.corners = {
            corner.name: (corner.point.x, corner.point.y)
            for corner in message.corners
            if corner.name in REQUIRED_CORNERS
        }
        self._try_write()

    def _try_write(self) -> None:
        if not self.write_enabled or self._written:
            return
        if self.current_state not in (
            CompetitionStatus.REPORTING,
            CompetitionStatus.DONE,
        ):
            return
        if not self.received_stable_objects:
            self._block("Waiting for confirmed map-frame object observations.")
            return
        if self.group_number <= 0:
            self._block("group_number must be a positive integer before writing.")
            return
        if not self.output_directory:
            self._block("output_directory is required before writing.")
            return

        directory = Path(self.output_directory)
        if not directory.is_absolute() or not directory.is_dir():
            self._block(
                "output_directory must be an existing absolute directory before "
                "writing."
            )
            return
        try:
            document = build_answer_document(
                self.targets,
                self.stable_objects,
                self.corners,
                self.map_aligned_to_gazebo,
            )
        except ValueError as error:
            self._block(str(error))
            return

        output_path = directory / f"{self.group_number}_answer.json"
        try:
            with output_path.open("x", encoding="utf-8") as answer_file:
                json.dump(document, answer_file, ensure_ascii=False, indent=2)
                answer_file.write("\n")
        except FileExistsError:
            self._block(
                f"Refusing to overwrite existing submission: {output_path}"
            )
            return
        except OSError as error:
            self._block(f"Unable to write {output_path}: {error}")
            return

        self._written = True
        self.get_logger().info(
            f"Wrote scorer-compatible answer from live observations: {output_path}"
        )

    def _block(self, reason: str) -> None:
        if reason != self._last_blocker:
            self.get_logger().warning(f"Answer not written: {reason}")
            self._last_blocker = reason


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AnswerWriter()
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
