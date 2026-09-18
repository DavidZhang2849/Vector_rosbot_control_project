"""Collect three requested classes, write the answer, then run the scorer."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import subprocess
import sys
import time
from typing import Sequence

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from vector_rosbot_interfaces.msg import DetectedObjectArray
from vector_rosbot_interfaces.srv import SetTaskTargets
from vector_rosbot_task_manager.answer_writer import build_answer_document

from .corner_publisher import load_corner_file


def normalize_classes(value: str) -> list[str]:
    classes = list(
        dict.fromkeys(
            "_".join(item.strip().lower().split())
            for item in value.split(",")
            if item.strip()
        )
    )
    if len(classes) != 3:
        raise ValueError(
            "exactly three distinct object names are required, separated by ','"
        )
    return classes


def split_application_and_ros_args(argv: Sequence[str]) -> tuple[list[str], list[str]]:
    values = list(argv)
    if "--ros-args" not in values:
        return values, []
    index = values.index("--ros-args")
    return values[:index], values[index:]


class ScoreObjects(Node):
    def __init__(
        self,
        classes: Sequence[str],
        group_number: int,
        output_directory: Path,
        scorer_path: Path,
        ground_truth_path: Path,
        corners_path: Path,
        release_delay: float,
        run_scorer: bool,
    ) -> None:
        super().__init__(
            "score_objects",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        self.classes = list(classes)
        self.group_number = group_number
        self.output_directory = output_directory
        self.scorer_path = scorer_path
        self.ground_truth_path = ground_truth_path
        self.release_delay = max(0.0, release_delay)
        self.run_scorer = run_scorer
        self.frame_id, self.corners = load_corner_file(corners_path)

        self.objects: list[tuple[str, float, float]] = []
        self.received_objects = False
        self.release_at: float | None = None
        self.targets_pending = False
        self.targets_set = False
        self.finished = False
        self.exit_code = 1

        retained_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            DetectedObjectArray,
            "/vector/perception/stable_objects",
            self._on_objects,
            retained_qos,
        )
        self.create_subscription(
            String,
            "/vector/navigation/sequence_status",
            self._on_navigation_status,
            retained_qos,
        )
        self.target_client = self.create_client(
            SetTaskTargets, "/vector/perception/set_targets"
        )
        self.create_timer(0.25, self._tick)
        self.get_logger().info(
            "评分已启动，目标类别：" + ", ".join(self.classes)
        )
        self.get_logger().info(
            "等待航点导航完成；答案将写入 "
            f"{self.output_directory / f'{self.group_number}_answer.json'}"
        )

    def _set_targets(self) -> None:
        if self.targets_set or self.targets_pending:
            return
        if not self.target_client.service_is_ready():
            return
        request = SetTaskTargets.Request()
        request.target_classes = self.classes
        future = self.target_client.call_async(request)
        future.add_done_callback(self._targets_response)
        self.targets_pending = True

    def _targets_response(self, future) -> None:
        self.targets_pending = False
        try:
            response = future.result()
        except Exception as error:  # noqa: BLE001 - ROS future error is reported
            self.get_logger().warning(f"设置目标类别失败，将重试：{error}")
            return
        if not response.accepted:
            self.get_logger().warning(f"目标类别被拒绝，将重试：{response.message}")
            return
        self.targets_set = True
        self.get_logger().info(response.message)

    def _on_objects(self, message: DetectedObjectArray) -> None:
        if message.header.frame_id.lstrip("/") != self.frame_id:
            self.get_logger().warning(
                f"忽略 {message.header.frame_id!r} 坐标系的稳定物体；需要 map"
            )
            return
        self.objects = [
            (
                detected.class_name,
                float(detected.pose.position.x),
                float(detected.pose.position.y),
            )
            for detected in message.objects
        ]
        self.received_objects = True

    def _on_navigation_status(self, message: String) -> None:
        outcome = message.data.split(":", 1)[0].strip().lower()
        if outcome in ("complete", "completed", "done") and self.release_at is None:
            self.release_at = time.monotonic() + self.release_delay
            self.get_logger().info(
                f"已到达最终航点，{self.release_delay:.1f} 秒后冻结答案"
            )
        elif outcome == "error":
            self.get_logger().error(f"航点导航失败：{message.data}")

    def _tick(self) -> None:
        if self.finished:
            return
        self._set_targets()
        if self.release_at is None or time.monotonic() < self.release_at:
            return
        if not self.targets_set or not self.received_objects:
            self.get_logger().info(
                "等待目标类别服务与稳定物体快照。",
                throttle_duration_sec=5.0,
            )
            return
        self._write_and_score()

    def _write_and_score(self) -> None:
        try:
            document = build_answer_document(
                self.classes,
                self.objects,
                self.corners,
                map_aligned_to_gazebo=False,
            )
            self.output_directory.mkdir(parents=True, exist_ok=True)
            answer_path = self.output_directory / f"{self.group_number}_answer.json"
            with answer_path.open("x", encoding="utf-8") as stream:
                json.dump(
                    document,
                    stream,
                    ensure_ascii=False,
                    indent=2,
                    allow_nan=False,
                )
                stream.write("\n")
        except (OSError, ValueError) as error:
            self.get_logger().error(f"答案写入失败：{error}")
            self.finished = True
            self.exit_code = 2
            return

        self.get_logger().info(f"答案已写入：{answer_path}")
        self.exit_code = 0
        if self.run_scorer:
            if not self.scorer_path.is_file() or not self.ground_truth_path.is_file():
                self.get_logger().error(
                    "答案已生成，但评分器或真值文件不存在："
                    f"{self.scorer_path}, {self.ground_truth_path}"
                )
                self.exit_code = 3
            else:
                result = subprocess.run(
                    [
                        sys.executable,
                        str(self.scorer_path),
                        str(self.output_directory),
                        str(self.ground_truth_path),
                    ],
                    check=False,
                )
                self.exit_code = int(result.returncode)
        self.finished = True


def make_parser() -> argparse.ArgumentParser:
    home = Path.home()
    parser = argparse.ArgumentParser(
        description=(
            "Set exactly three comma-separated target classes, wait for the final "
            "waypoint, write the answer JSON, and run the official scorer."
        )
    )
    parser.add_argument("classes", help="Three names, for example apple,bowl,coke_can")
    parser.add_argument("--group-number", type=int, default=1)
    parser.add_argument(
        "--output-directory",
        type=Path,
        default=(
            home
            / "husarion_rosbot_ws"
            / "src"
            / "vector_rosbot_control_project"
            / "scoring_output"
            / "submissions"
        ),
    )
    parser.add_argument(
        "--scorer",
        type=Path,
        default=home / "vector_scoring" / "scoring" / "score_submission.py",
    )
    parser.add_argument(
        "--ground-truth",
        type=Path,
        default=home / "vector_scoring" / "scoring" / "example_ground_truth.json",
    )
    parser.add_argument("--release-delay", type=float, default=12.0)
    parser.add_argument(
        "--no-score",
        action="store_true",
        help="Write the answer but do not invoke score_submission.py.",
    )
    return parser


def main(args=None) -> None:
    raw_args = list(sys.argv[1:] if args is None else args)
    application_args, ros_args = split_application_and_ros_args(raw_args)
    arguments = make_parser().parse_args(application_args)
    try:
        classes = normalize_classes(arguments.classes)
    except ValueError as error:
        make_parser().error(str(error))
    if arguments.group_number <= 0:
        make_parser().error("--group-number must be positive")

    corners_path = (
        Path(get_package_share_directory("vector_rosbot_scoring"))
        / "config"
        / "living_room_corners.yaml"
    )
    rclpy.init(args=ros_args)
    node = ScoreObjects(
        classes=classes,
        group_number=arguments.group_number,
        output_directory=arguments.output_directory.expanduser().resolve(),
        scorer_path=arguments.scorer.expanduser().resolve(),
        ground_truth_path=arguments.ground_truth.expanduser().resolve(),
        corners_path=corners_path,
        release_delay=arguments.release_delay,
        run_scorer=not arguments.no_score,
    )
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.25)
    except KeyboardInterrupt:
        node.get_logger().warning("评分流程被用户中断。")
        node.exit_code = 130
    finally:
        exit_code = node.exit_code
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(exit_code)


if __name__ == "__main__":
    main()
