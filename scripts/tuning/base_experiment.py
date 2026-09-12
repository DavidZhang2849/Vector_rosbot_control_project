#!/usr/bin/env python3
"""Run a scripted chassis experiment against the running simulation.

One process, one rclpy node:

* publishes test commands on ``/vector/cmd_vel_raw`` (so the safety
  ``velocity_limiter`` stays in the loop and ``/cmd_vel`` is what the driver
  actually receives);
* subscribes to the commanded/actual velocity, the four wheel joints, the
  controller wheel odometry and the Gazebo ground-truth model pose;
* teleports the robot to a known start pose between experiments through the
  Gazebo ``/world/<world>/set_pose`` service (same Gazebo partition as the
  running server);
* writes one CSV per experiment plus a JSON summary.

Nothing here injects or fakes the odometry under test: odometry comes from the
controller and truth comes from Gazebo.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage

WHEEL_JOINTS = ("fl_wheel_joint", "fr_wheel_joint", "rl_wheel_joint", "rr_wheel_joint")

# One row per sample; every field is optional so a missing topic degrades to "".
CSV_FIELDS = [
    "t_sim",
    "t_wall",
    "phase",
    "cmd_raw_x",
    "cmd_raw_y",
    "cmd_raw_z",
    "cmd_x",
    "cmd_y",
    "cmd_z",
    "fl_pos",
    "fr_pos",
    "rl_pos",
    "rr_pos",
    "fl_vel",
    "fr_vel",
    "rl_vel",
    "rr_vel",
    "odom_x",
    "odom_y",
    "odom_yaw",
    "odom_vx",
    "odom_vy",
    "odom_wz",
    "truth_x",
    "truth_y",
    "truth_z",
    "truth_yaw",
]


def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_of(quaternion: Any) -> float:
    return math.atan2(
        2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z),
    )


class Sample:
    __slots__ = (
        "t_sim",
        "t_wall",
        "phase",
        "cmd_raw",
        "cmd",
        "joint_pos",
        "joint_vel",
        "odom",
        "truth",
    )

    def __init__(self) -> None:
        self.t_sim: float = 0.0
        self.t_wall: float = time.monotonic()
        self.phase: str = ""
        self.cmd_raw: tuple[float, float, float] | None = None
        self.cmd: tuple[float, float, float] | None = None
        self.joint_pos: dict[str, float] = {}
        self.joint_vel: dict[str, float] = {}
        self.odom: tuple[float, float, float, float, float, float] | None = None
        self.truth: tuple[float, float, float, float] | None = None

    def row(self) -> dict[str, Any]:
        row: dict[str, Any] = {name: "" for name in CSV_FIELDS}
        row["t_sim"] = f"{self.t_sim:.6f}"
        row["t_wall"] = f"{self.t_wall:.6f}"
        row["phase"] = self.phase
        for prefix, value in (("cmd_raw", self.cmd_raw), ("cmd", self.cmd)):
            if value is not None:
                row[f"{prefix}_x"] = f"{value[0]:.6f}"
                row[f"{prefix}_y"] = f"{value[1]:.6f}"
                row[f"{prefix}_z"] = f"{value[2]:.6f}"
        for joint in WHEEL_JOINTS:
            short = joint.split("_")[0]
            if joint in self.joint_pos:
                row[f"{short}_pos"] = f"{self.joint_pos[joint]:.6f}"
            if joint in self.joint_vel:
                row[f"{short}_vel"] = f"{self.joint_vel[joint]:.6f}"
        if self.odom is not None:
            (
                row["odom_x"],
                row["odom_y"],
                row["odom_yaw"],
                row["odom_vx"],
                row["odom_vy"],
                row["odom_wz"],
            ) = (f"{v:.6f}" for v in self.odom)
        if self.truth is not None:
            (
                row["truth_x"],
                row["truth_y"],
                row["truth_z"],
                row["truth_yaw"],
            ) = (f"{v:.6f}" for v in self.truth)
        return row


class BaseExperimentNode(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__(
            "base_experiment",
            parameter_overrides=[
                Parameter("use_sim_time", value=bool(args.use_sim_time))
            ],
        )
        self.args = args
        self.samples: list[Sample] = []
        self.current: Sample | None = None
        self.phase = "init"
        self.robot_frame = args.robot_frame
        self.truth_seen = 0
        self.truth_frames: set[str] = set()

        # Latest value of every input, refreshed by the callbacks at all times.
        # A recorded row copies this cache, so sampling does not depend on a
        # message arriving inside the sampling instant.
        self.latest_cmd_raw: tuple[float, float, float] | None = None
        self.latest_cmd: tuple[float, float, float] | None = None
        self.latest_joint_pos: dict[str, float] = {}
        self.latest_joint_vel: dict[str, float] = {}
        self.latest_odom: tuple[float, float, float, float, float, float] | None = None
        self.latest_truth: tuple[float, float, float, float] | None = None

        self.raw_pub = self.create_publisher(Twist, args.raw_topic, 10)
        # Keep the latest value of each input; sampling copies the cache so
        # every recorded row is a consistent snapshot with one sim timestamp.
        self.create_subscription(Twist, args.raw_topic, self._on_raw, 20)
        self.create_subscription(Twist, args.cmd_topic, self._on_cmd, 20)
        self.create_subscription(JointState, "/joint_states", self._on_joints, 20)
        self.create_subscription(Odometry, args.odom_topic, self._on_odom, 20)
        self.create_subscription(TFMessage, args.truth_topic, self._on_truth, 50)

    # --- subscriptions -----------------------------------------------------
    def _on_raw(self, msg: Twist) -> None:
        self.latest_cmd_raw = (msg.linear.x, msg.linear.y, msg.angular.z)

    def _on_cmd(self, msg: Twist) -> None:
        self.latest_cmd = (msg.linear.x, msg.linear.y, msg.angular.z)

    def _on_joints(self, msg: JointState) -> None:
        for name, position in zip(msg.name, msg.position):
            if name in WHEEL_JOINTS:
                self.latest_joint_pos[name] = position
        for name, velocity in zip(msg.name, msg.velocity):
            if name in WHEEL_JOINTS:
                self.latest_joint_vel[name] = velocity

    def _on_odom(self, msg: Odometry) -> None:
        pose = msg.pose.pose
        self.latest_odom = (
            pose.position.x,
            pose.position.y,
            yaw_of(pose.orientation),
            msg.twist.twist.linear.x,
            msg.twist.twist.linear.y,
            msg.twist.twist.angular.z,
        )

    def _on_truth(self, msg: TFMessage) -> None:
        for transform in msg.transforms:
            self.truth_frames.add(transform.child_frame_id)
            if transform.child_frame_id != self.robot_frame:
                continue
            translation = transform.transform.translation
            self.latest_truth = (
                translation.x,
                translation.y,
                translation.z,
                yaw_of(transform.transform.rotation),
            )
            self.truth_seen += 1

    # --- helpers -----------------------------------------------------------
    def publish(self, vx: float, vy: float, wz: float) -> None:
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.angular.z = float(wz)
        self.raw_pub.publish(msg)

    def sample(self, phase: str, t_sim: float) -> None:
        """Record one row from the cached latest inputs."""
        sample = Sample()
        sample.t_sim = t_sim
        sample.phase = phase
        sample.cmd_raw = self.latest_cmd_raw
        sample.cmd = self.latest_cmd
        sample.joint_pos = dict(self.latest_joint_pos)
        sample.joint_vel = dict(self.latest_joint_vel)
        sample.odom = self.latest_odom
        sample.truth = self.latest_truth
        self.current = sample

    def finish_sample(self) -> None:
        if self.current is not None:
            self.samples.append(self.current)
            self.current = None

    def sleep_sim(self, seconds: float) -> None:
        """Wait until ``seconds`` of simulated time have elapsed."""
        deadline = self.get_clock().now().nanoseconds + int(seconds * 1e9)
        while rclpy.ok() and self.get_clock().now().nanoseconds < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)


def teleport(args: argparse.Namespace, x: float, y: float, z: float, yaw: float) -> bool:
    """Move the robot with the Gazebo set_pose service (not a ROS teleport)."""
    request = (
        f'name: "{args.model_name}", '
        f"position: {{x: {x}, y: {y}, z: {z}}}, "
        f"orientation: {{x: 0.0, y: 0.0, z: {math.sin(yaw / 2.0)}, "
        f"w: {math.cos(yaw / 2.0)}}}"
    )
    executable = shutil.which("ign") or shutil.which("gz")
    if executable is None:
        return False
    command = [
        executable,
        "service",
        "-s",
        f"/world/{args.world_name}/set_pose",
        "--reqtype",
        "ignition.msgs.Pose",
        "--reptype",
        "ignition.msgs.Boolean",
        "--timeout",
        "3000",
        "--req",
        request,
    ]
    try:
        completed = subprocess.run(
            command,
            capture_output=True,
            text=True,
            timeout=10,
            env=os.environ.copy(),
        )
    except (subprocess.TimeoutExpired, OSError) as error:
        print(f"[teleport] failed: {error}", file=sys.stderr)
        return False
    ok = "true" in completed.stdout.lower() or "data: true" in completed.stdout.lower()
    if not ok and args.verbose:
        print(
            f"[teleport] rc={completed.returncode} out={completed.stdout.strip()!r} "
            f"err={completed.stderr.strip()!r}",
            file=sys.stderr,
        )
    return ok


def run_plan(node: BaseExperimentNode, plan: list[dict[str, Any]], out_dir: Path) -> dict:
    args = node.args
    results: list[dict[str, Any]] = []
    index = 0
    for experiment in plan:
        name = experiment["name"]
        index += 1
        print(f"[{index}/{len(plan)}] {name}", flush=True)
        summary: dict[str, Any] = {"name": name, "experiment": experiment}

        if experiment.get("teleport", True):
            target = experiment.get("start_pose") or args.start_pose
            ok = teleport(args, target["x"], target["y"], target.get("z", args.start_z), target["yaw"])
            summary["teleport_ok"] = bool(ok)
            if not ok:
                summary["invalid"] = "teleport_failed"
                results.append(summary)
                continue

        node.samples = []
        node.publish(0.0, 0.0, 0.0)
        # settle: let contacts and the controller settle before recording
        node.sleep_sim(experiment.get("settle", args.settle))

        node.phase = f"{name}:idle"
        node.sleep_sim(experiment.get("idle", args.idle))

        hold = float(experiment.get("hold", 1.0))
        cmd = experiment.get("cmd", {})
        vx, vy, wz = float(cmd.get("vx", 0.0)), float(cmd.get("vy", 0.0)), float(cmd.get("wz", 0.0))
        rate = args.command_rate
        period = 1.0 / rate
        stop_publishing = bool(experiment.get("stop_publishing", False))

        sample_period_ns = int(1e9 / args.sample_rate)
        node.phase = f"{name}:run"
        sent = 0
        now_ns = node.get_clock().now().nanoseconds
        next_send = now_ns
        next_sample = now_ns
        deadline = now_ns + int(hold * 1e9)
        wall_deadline = time.monotonic() + hold * args.max_wall_per_sim_second + 30.0
        # One loop drives commands and sampling from the same sim clock, so a
        # row is a genuine snapshot of the same instant the command was due.
        while rclpy.ok() and node.get_clock().now().nanoseconds < deadline:
            rclpy.spin_once(node, timeout_sec=0.002)  # drain incoming messages
            now_ns = node.get_clock().now().nanoseconds
            if now_ns >= next_send:
                node.publish(vx, vy, wz)
                sent += 1
                next_send += int(period * 1e9)
                if next_send < now_ns:
                    next_send = now_ns + int(period * 1e9)
            if now_ns >= next_sample:
                node.sample(node.phase, now_ns / 1e9)
                rclpy.spin_once(node, timeout_sec=0.0)
                node.finish_sample()
                next_sample += sample_period_ns
                if next_sample < now_ns:
                    next_sample = now_ns + sample_period_ns
            if time.monotonic() > wall_deadline:
                summary["warning"] = "run phase hit wall-clock guard"
                print(f"    WARNING: {name} run phase hit the wall-clock guard")
                break
        summary["commands_sent"] = sent

        # Stop publishing on purpose for the watchdog test, otherwise command 0.
        tail = float(experiment.get("tail", args.tail))
        node.phase = f"{name}:stop"
        deadline = node.get_clock().now().nanoseconds + int(tail * 1e9)
        wall_deadline = time.monotonic() + tail * args.max_wall_per_sim_second + 30.0
        next_sample = node.get_clock().now().nanoseconds
        while rclpy.ok() and node.get_clock().now().nanoseconds < deadline:
            if time.monotonic() > wall_deadline:
                summary["warning"] = "stop phase hit wall-clock guard"
                print(f"    WARNING: {name} stop phase hit the wall-clock guard")
                break
            rclpy.spin_once(node, timeout_sec=0.002)
            now_ns = node.get_clock().now().nanoseconds
            if not stop_publishing and now_ns >= next_send:
                node.publish(0.0, 0.0, 0.0)
                next_send = now_ns + int(period * 1e9)
            if now_ns >= next_sample:
                node.sample(node.phase, now_ns / 1e9)
                rclpy.spin_once(node, timeout_sec=0.0)
                node.finish_sample()
                next_sample += sample_period_ns
                if next_sample < now_ns:
                    next_sample = now_ns + sample_period_ns

        node.publish(0.0, 0.0, 0.0)

        csv_path = out_dir / f"{name}.csv"
        with csv_path.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=CSV_FIELDS)
            writer.writeheader()
            for sample in node.samples:
                writer.writerow(sample.row())
        summary["csv"] = str(csv_path)
        summary["rows"] = len(node.samples)
        results.append(summary)
        print(f"    rows={len(node.samples)} -> {csv_path.name}", flush=True)

    return {"experiments": results, "truth_frames_seen": sorted(node.truth_frames)}


def build_default_plan(args: argparse.Namespace) -> list[dict[str, Any]]:
    """The default chassis matrix: static, straight, turn, stop, timeout.

    Hold times are derived from a target travel distance / rotation angle so
    that every speed covers the same path length (fair comparison) and the
    robot stays inside the area verified free by map_clearance.py.
    """
    plan: list[dict[str, Any]] = []
    plan.append({"name": "static_10s", "cmd": {}, "hold": 10.0, "tail": 2.0, "idle": 1.0})
    for label, speed in (("005", 0.05), ("010", 0.10), ("020", 0.20)):
        hold = args.straight_distance / speed
        plan.append({"name": f"fwd_{label}", "cmd": {"vx": speed}, "hold": hold, "tail": 3.0})
        plan.append({"name": f"back_{label}", "cmd": {"vx": -speed}, "hold": hold, "tail": 3.0})
    for label, rate, angle_deg in (
        ("010", 0.10, 90.0),
        ("020", 0.20, 180.0),
        ("040", 0.40, 360.0),
    ):
        hold = math.radians(angle_deg) / rate
        plan.append({"name": f"ccw_{label}", "cmd": {"wz": rate}, "hold": hold, "tail": 3.0})
        plan.append({"name": f"cw_{label}", "cmd": {"wz": -rate}, "hold": hold, "tail": 3.0})
    plan.append(
        {
            "name": "step_stop",
            "cmd": {"vx": 0.10},
            "hold": 3.0,
            "tail": 4.0,
        }
    )
    plan.append(
        {
            "name": "timeout_stop",
            "cmd": {"vx": 0.10},
            "hold": 3.0,
            "tail": 4.0,
            "stop_publishing": True,
        }
    )
    return plan


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--tag", default="")
    parser.add_argument("--plan", default="", help="JSON file with an experiment list")
    parser.add_argument("--only", default="", help="comma separated experiment-name filter")
    parser.add_argument("--raw-topic", default="/vector/cmd_vel_raw")
    parser.add_argument("--cmd-topic", default="/cmd_vel")
    parser.add_argument("--odom-topic", default="/odometry/wheels")
    parser.add_argument("--truth-topic", default="/gazebo/dynamic_pose")
    parser.add_argument("--world-name", default="robocup_home")
    parser.add_argument("--model-name", default="rosbot")
    parser.add_argument("--robot-frame", default="rosbot")
    parser.add_argument("--map-world-origin-x", type=float, default=-1.0)
    parser.add_argument("--map-world-origin-y", type=float, default=-2.0)
    parser.add_argument(
        "--start-pose",
        default="",
        help="default start pose as map 'x,y,yaw'; converted to world with the map origin",
    )
    parser.add_argument("--start-z", type=float, default=0.10)
    parser.add_argument("--settle", type=float, default=4.0)
    parser.add_argument("--idle", type=float, default=2.0)
    parser.add_argument("--tail", type=float, default=3.0)
    parser.add_argument(
        "--straight-distance",
        type=float,
        default=0.6,
        help="target travel per straight-line experiment in metres",
    )
    parser.add_argument("--command-rate", type=float, default=20.0)
    parser.add_argument(
        "--sample-rate", type=float, default=50.0, help="recorded rows per sim second"
    )
    parser.add_argument("--verbose", action="store_true")
    parser.add_argument(
        "--use-sim-time",
        dest="use_sim_time",
        action="store_true",
        default=True,
        help="schedule holds on the simulated clock (default, required)",
    )
    parser.add_argument(
        "--no-use-sim-time", dest="use_sim_time", action="store_false"
    )
    parser.add_argument(
        "--max-wall-per-sim-second",
        type=float,
        default=3.0,
        help="abort a phase when wall time exceeds this factor of sim time",
    )
    args = parser.parse_args(argv)

    if args.start_pose:
        parts = [float(v) for v in args.start_pose.replace(",", " ").split()]
        args.start_pose = {
            "x": parts[0] + args.map_world_origin_x,
            "y": parts[1] + args.map_world_origin_y,
            "yaw": parts[2] if len(parts) > 2 else 0.0,
        }
    else:
        args.start_pose = {"x": -4.0, "y": -0.5, "yaw": 0.0}

    out_dir = Path(args.out_dir).expanduser().resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    if args.plan:
        plan = json.loads(Path(args.plan).read_text(encoding="utf-8"))
    else:
        plan = build_default_plan(args)
    if args.only:
        wanted = {item.strip() for item in args.only.split(",") if item.strip()}
        plan = [item for item in plan if item["name"] in wanted]
    if not plan:
        print("no experiments selected", file=sys.stderr)
        return 2

    rclpy.init()
    node = BaseExperimentNode(args)
    # Wait for the ground-truth stream before commanding anything.
    wait_until = time.monotonic() + 20.0
    while rclpy.ok() and node.truth_seen == 0 and time.monotonic() < wait_until:
        rclpy.spin_once(node, timeout_sec=0.1)
    print(
        f"[base_experiment] truth frames seen: {sorted(node.truth_frames)} "
        f"(robot frame '{args.robot_frame}', samples={node.truth_seen})",
        flush=True,
    )
    status = 0
    try:
        report = run_plan(node, plan, out_dir)
        report["tag"] = args.tag
        report["start_pose_world"] = args.start_pose
        report["raw_topic"] = args.raw_topic
        report["cmd_topic"] = args.cmd_topic
        report["odom_topic"] = args.odom_topic
        report["truth_topic"] = args.truth_topic
        report["command_rate"] = args.command_rate
        if node.truth_seen == 0:
            report["invalid"] = "no_ground_truth"
        (out_dir / "experiment_summary.json").write_text(
            json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8"
        )
    except KeyboardInterrupt:
        status = 130
    finally:
        # Always try to leave the base stopped.
        for _ in range(20):
            node.publish(0.0, 0.0, 0.0)
            rclpy.spin_once(node, timeout_sec=0.02)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return status


if __name__ == "__main__":
    raise SystemExit(main())
