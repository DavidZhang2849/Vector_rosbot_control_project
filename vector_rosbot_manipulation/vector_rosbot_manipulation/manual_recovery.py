"""Manual grasp recovery: fold the arm and drive back to the last waypoint.

Run this after a failed grasp when the base is left somewhere near the table:

    ros2 run vector_rosbot_manipulation recover_to_dining_table

The command folds the manipulator, drives the base back to the recorded
``dining_table_approach`` waypoint from ``vector_rosbot_mapping`` and stops
there, leaving the robot idle and ready for the next command.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
import threading
import time
from typing import List, Sequence, Tuple

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.executors import MultiThreadedExecutor
import yaml

from .manual_minimal_pick import (
    ExecutionFailure,
    ManualMinimalPick,
    PlanningFailure,
    waypoint_goal,
)


DEFAULT_WAYPOINT = "dining_table_approach"


def split_application_and_ros_args(argv: Sequence[str]) -> Tuple[List[str], List[str]]:
    """Separate CLI flags from a trailing ``--ros-args`` block."""

    values = list(argv)
    if "--ros-args" not in values:
        return values, []
    index = values.index("--ros-args")
    return values[:index], values[index:]


def load_waypoint(
    path: Path, name: str
) -> Tuple[str, List[float], List[float]]:
    """Read one verified waypoint pose as (frame, position, orientation)."""

    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    except (OSError, yaml.YAMLError) as error:
        raise ValueError(f"cannot load regions file {path}: {error}") from error
    frame_id = str(data.get("frame_id", "")).strip()
    if not frame_id:
        raise ValueError("regions file has no frame_id")
    regions = data.get("regions", {})
    if not isinstance(regions, dict):
        raise ValueError("regions must be a mapping")
    region = regions.get(name)
    if not isinstance(region, dict):
        raise ValueError(f"regions file has no waypoint '{name}'")
    if not bool(region.get("verified", False)):
        raise ValueError(f"waypoint '{name}' is not enabled (verified: false)")

    position = region.get("position", [])
    orientation = region.get("orientation", [])
    if len(position) != 3 or len(orientation) != 4:
        raise ValueError(f"waypoint '{name}' has malformed coordinates")
    try:
        position = [float(value) for value in position]
        orientation = [float(value) for value in orientation]
    except (TypeError, ValueError) as error:
        raise ValueError(
            f"waypoint '{name}' has non-numeric coordinates"
        ) from error
    norm = sum(value * value for value in orientation) ** 0.5
    if abs(norm - 1.0) > 1e-3:
        raise ValueError(
            f"waypoint '{name}' quaternion norm is {norm:.6f}, not 1"
        )
    return frame_id, position, orientation


def main(args=None) -> None:
    raw_args = list(sys.argv[1:] if args is None else args)
    application_args, ros_args = split_application_and_ros_args(raw_args)
    parser = argparse.ArgumentParser(
        description=(
            "Manual grasp recovery: fold the manipulator and drive the base "
            "back to the last grasp waypoint."
        )
    )
    parser.add_argument(
        "--waypoint",
        default=DEFAULT_WAYPOINT,
        help=f"recorded waypoint to return to (default: {DEFAULT_WAYPOINT})",
    )
    parser.add_argument(
        "--regions-file",
        default="",
        help=(
            "regions.yaml to read the waypoint from "
            "(default: vector_rosbot_mapping/config/regions.yaml)"
        ),
    )
    parser.add_argument(
        "--hold",
        action="store_true",
        help=(
            "keep the node running idle after the recovery instead of "
            "exiting; stop it with Ctrl+C"
        ),
    )
    arguments = parser.parse_args(application_args)

    if arguments.regions_file:
        regions_path = Path(arguments.regions_file)
    else:
        regions_path = (
            Path(get_package_share_directory("vector_rosbot_mapping"))
            / "config"
            / "regions.yaml"
        )
    try:
        frame_id, position, orientation = load_waypoint(
            regions_path, arguments.waypoint
        )
    except ValueError as error:
        print(f"recover_to_dining_table: {error}", file=sys.stderr)
        raise SystemExit(2)

    parameters = (
        Path(get_package_share_directory("vector_rosbot_manipulation"))
        / "config"
        / "manipulation.yaml"
    )
    # Simulation defaults come first so an explicit --ros-args override (real
    # robot: use_sim_time:=false odom_topic:=/odometry/filtered) still wins;
    # execute:=true is forced last because folding needs MoveIt execution.
    forwarded = [
        "--ros-args",
        "--params-file",
        str(parameters),
        "-p",
        "use_sim_time:=true",
        "-p",
        "odom_topic:=/odometry/ground_truth",
        *ros_args[1:],
        "-p",
        "execute:=true",
    ]
    rclpy.init(args=forwarded)
    node = ManualMinimalPick()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    exit_code = 0
    try:
        node.recover_to_waypoint(
            frame_id, position, orientation, arguments.waypoint
        )
    except PlanningFailure as error:
        node.get_logger().error(f"恢复失败（规划）：{error}")
        exit_code = 2
    except ExecutionFailure as error:
        node.get_logger().error(f"恢复失败（执行）：{error}")
        exit_code = 3
    except KeyboardInterrupt:
        node.get_logger().warning("恢复命令被用户中断。")
        exit_code = 130

    if exit_code == 0:
        node.get_logger().info(
            f"恢复完成：机械臂已 folded，底盘已回到 '{arguments.waypoint}'，"
            "等待下一步指令。"
        )
        if arguments.hold:
            node.get_logger().info(
                "--hold：节点保持运行，可继续下发指令；按 Ctrl+C 退出。"
            )
            try:
                while rclpy.ok():
                    time.sleep(0.2)
            except KeyboardInterrupt:
                node.get_logger().info("收到中断，退出恢复节点。")

    executor.shutdown()
    spin_thread.join(timeout=2.0)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    raise SystemExit(exit_code)


if __name__ == "__main__":
    main()
