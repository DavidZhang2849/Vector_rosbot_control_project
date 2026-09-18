"""Command-line wrapper that executes one named-object grasp."""

import argparse
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory

from .manual_minimal_pick import main as run_manual_pick


def split_application_and_ros_args(argv):
    values = list(argv)
    if "--ros-args" not in values:
        return values, []
    index = values.index("--ros-args")
    return values[:index], values[index:]


def main(args=None) -> None:
    raw_args = list(sys.argv[1:] if args is None else args)
    application_args, ros_args = split_application_and_ros_args(raw_args)
    parser = argparse.ArgumentParser(
        description="Execute one YOLO-targeted grasp after waypoint navigation."
    )
    parser.add_argument("object_name", help="Catalogue/YOLO object class to grasp")
    parser.add_argument(
        "--plan-only",
        action="store_true",
        help="Plan and validate the grasp without moving the arm or gripper.",
    )
    arguments = parser.parse_args(application_args)
    object_name = "_".join(arguments.object_name.strip().lower().split())
    if not object_name:
        parser.error("object_name must not be empty")

    parameters = (
        Path(get_package_share_directory("vector_rosbot_manipulation"))
        / "config"
        / "manipulation.yaml"
    )
    forwarded = [
        "--ros-args",
        *ros_args[1:],
        "--params-file",
        str(parameters),
        "-p",
        f"object_name:={object_name}",
        "-p",
        f"execute:={'false' if arguments.plan_only else 'true'}",
        "-p",
        "use_sim_time:=true",
        "-p",
        "odom_topic:=/odometry/ground_truth",
    ]
    run_manual_pick(args=forwarded)


if __name__ == "__main__":
    main()
