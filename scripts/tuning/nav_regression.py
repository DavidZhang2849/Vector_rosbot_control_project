#!/usr/bin/env python3
"""Bounded navigation regression: send Nav2 goals and score the true outcome.

Records, for each goal:

* the full command chain (``/cmd_vel_nav`` -> ``/vector/cmd_vel_raw`` ->
  ``/cmd_vel``) so a broken remap or a stuck smoother is visible;
* wheel odometry and AMCL's own pose;
* the Gazebo ground-truth pose, converted into the ``map`` frame with the
  fixed ``map_world_origin`` transform, which is what the goal is compared
  against (AMCL is never used as its own reference).

Outputs one CSV per goal plus a JSON summary with success, final position/yaw
error, sim/wall duration and the maximum angular command actually delivered.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from tf2_msgs.msg import TFMessage

FIELDS = [
    "t_sim", "t_wall", "phase",
    "cmd_nav_x", "cmd_nav_z", "cmd_raw_x", "cmd_raw_z", "cmd_x", "cmd_z",
    "odom_x", "odom_y", "odom_yaw", "odom_vx", "odom_wz",
    "amcl_x", "amcl_y", "amcl_yaw",
    "truth_x", "truth_y", "truth_yaw",
    "dist_to_goal", "yaw_to_goal",
]


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class NavRegression(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("nav_regression",
                         parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.args = args
        self.rows: list[dict] = []
        self.phase = "init"
        self.goal_map = (0.0, 0.0, 0.0)
        self.latest: dict[str, object] = {}
        self._action = ActionClient(self, NavigateToPose, args.action_name)
        for topic, key in (("/cmd_vel_nav", "cmd_nav"), ("/vector/cmd_vel_raw", "cmd_raw"),
                           ("/cmd_vel", "cmd")):
            self.create_subscription(Twist, topic, self._twist_cb(key), 20)
        self.create_subscription(Odometry, args.odom_topic, self._odom_cb, 20)
        self.create_subscription(PoseWithCovarianceStamped, args.amcl_topic, self._amcl_cb, 20)
        self.create_subscription(TFMessage, args.truth_topic, self._truth_cb, 50)

    def _twist_cb(self, key: str):
        def cb(msg: Twist) -> None:
            self.latest[key] = (msg.linear.x, msg.angular.z)
        return cb

    def _odom_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose
        self.latest["odom"] = (p.position.x, p.position.y, yaw_of(p.orientation),
                               msg.twist.twist.linear.x, msg.twist.twist.angular.z)

    def _amcl_cb(self, msg: PoseWithCovarianceStamped) -> None:
        p = msg.pose.pose
        self.latest["amcl"] = (p.position.x, p.position.y, yaw_of(p.orientation))

    def _truth_cb(self, msg: TFMessage) -> None:
        for tf in msg.transforms:
            if tf.child_frame_id != self.args.robot_frame:
                continue
            t = tf.transform.translation
            self.latest["truth_world"] = (t.x, t.y, yaw_of(tf.transform.rotation))

    def truth_map(self) -> tuple[float, float, float] | None:
        w = self.latest.get("truth_world")
        if w is None:
            return None
        return (w[0] - self.args.map_world_origin_x,
                w[1] - self.args.map_world_origin_y,
                wrap(w[2] - self.args.map_world_origin_yaw))

    def sample(self, phase: str) -> None:
        row = {name: "" for name in FIELDS}
        row["t_sim"] = f"{self.get_clock().now().nanoseconds / 1e9:.6f}"
        row["t_wall"] = f"{time.monotonic():.6f}"
        row["phase"] = phase
        for key, prefix in (("cmd_nav", "cmd_nav"), ("cmd_raw", "cmd_raw"), ("cmd", "cmd")):
            value = self.latest.get(key)
            if value:
                row[f"{prefix}_x"], row[f"{prefix}_z"] = f"{value[0]:.6f}", f"{value[1]:.6f}"
        odom = self.latest.get("odom")
        if odom:
            for name, value in zip(("odom_x", "odom_y", "odom_yaw", "odom_vx", "odom_wz"), odom):
                row[name] = f"{value:.6f}"
        amcl = self.latest.get("amcl")
        if amcl:
            for name, value in zip(("amcl_x", "amcl_y", "amcl_yaw"), amcl):
                row[name] = f"{value:.6f}"
        truth = self.truth_map()
        if truth:
            for name, value in zip(("truth_x", "truth_y", "truth_yaw"), truth):
                row[name] = f"{value:.6f}"
            row["dist_to_goal"] = f"{math.hypot(truth[0] - self.goal_map[0], truth[1] - self.goal_map[1]):.6f}"
            row["yaw_to_goal"] = f"{wrap(truth[2] - self.goal_map[2]):.6f}"
        self.rows.append(row)


def run_goal(node: NavRegression, goal: dict, out_dir: Path, wait_timeout: float) -> dict:
    name = goal["name"]
    gx, gy, gyaw = goal["x"], goal["y"], goal.get("yaw", 0.0)
    node.goal_map = (gx, gy, gyaw)
    node.rows = []
    print(f"[nav] goal {name}: map=({gx:+.2f},{gy:+.2f},{gyaw:+.2f})", flush=True)

    if not node._action.wait_for_server(timeout_sec=wait_timeout):
        return {"name": name, "invalid": "action_server_unavailable"}

    from geometry_msgs.msg import PoseStamped
    pose = PoseStamped()
    pose.header.frame_id = "map"
    pose.header.stamp = node.get_clock().now().to_msg()
    pose.pose.position.x = gx
    pose.pose.position.y = gy
    pose.pose.orientation.z = math.sin(gyaw / 2.0)
    pose.pose.orientation.w = math.cos(gyaw / 2.0)
    goal_msg = NavigateToPose.Goal()
    goal_msg.pose = pose

    start_truth = node.truth_map()
    send = node._action.send_goal_async(goal_msg)
    rclpy.spin_until_future_complete(node, send, timeout_sec=wait_timeout)
    handle = send.result()
    if handle is None or not handle.accepted:
        node.sample(f"{name}:rejected")
        return {"name": name, "invalid": "goal_rejected", "start_map": start_truth}

    result_future = handle.get_result_async()
    deadline = time.monotonic() + goal.get("timeout", 180.0)
    max_ang = 0.0
    max_lin = 0.0
    samples = 0
    while rclpy.ok() and not result_future.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        node.sample(f"{name}:running")
        cmd = node.latest.get("cmd")
        if cmd:
            max_lin = max(max_lin, abs(cmd[0]))
            max_ang = max(max_ang, abs(cmd[1]))
        samples += 1
    timed_out = not result_future.done()
    if timed_out:
        handle.cancel_goal_async()
        for _ in range(40):
            rclpy.spin_once(node, timeout_sec=0.05)
            node.sample(f"{name}:cancel")
        status = "timeout"
    else:
        result = result_future.result()
        status = "succeeded" if result.status == 4 else f"status_{result.status}"
    for _ in range(20):
        rclpy.spin_once(node, timeout_sec=0.05)
        node.sample(f"{name}:settle")
    end_truth = node.truth_map()

    csv_path = out_dir / f"{name}.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(node.rows)

    summary: dict = {"name": name, "status": status, "csv": str(csv_path),
                     "goal_map": [gx, gy, gyaw], "samples": samples,
                     "max_cmd_linear": max_lin, "max_cmd_angular": max_ang}
    if start_truth:
        summary["start_truth_map"] = list(start_truth)
    if end_truth:
        summary["end_truth_map"] = list(end_truth)
        summary["final_position_error"] = math.hypot(end_truth[0] - gx, end_truth[1] - gy)
        summary["final_yaw_error"] = wrap(end_truth[2] - gyaw)
        summary["final_goal_dist_field"] = math.hypot(end_truth[0] - gx, end_truth[1] - gy)
    if start_truth and end_truth:
        summary["truth_path_length"] = math.hypot(end_truth[0] - start_truth[0],
                                                  end_truth[1] - start_truth[1])
    print(f"[nav]   -> {status} final_err="
          f"{summary.get('final_position_error', float('nan')):.3f} m "
          f"yaw_err={math.degrees(summary.get('final_yaw_error', 0.0)):.1f} deg", flush=True)
    return summary


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--goals", required=True, help="JSON list of goals")
    parser.add_argument("--action-name", default="/navigate_to_pose")
    parser.add_argument("--odom-topic", default="/odometry/wheels")
    parser.add_argument("--amcl-topic", default="/amcl_pose")
    parser.add_argument("--truth-topic", default="/gazebo/dynamic_pose")
    parser.add_argument("--robot-frame", default="rosbot")
    parser.add_argument("--map-world-origin-x", type=float, default=-1.0)
    parser.add_argument("--map-world-origin-y", type=float, default=-2.0)
    parser.add_argument("--map-world-origin-yaw", type=float, default=0.0)
    parser.add_argument("--wait-server", type=float, default=60.0)
    args = parser.parse_args()

    out_dir = Path(args.out_dir).expanduser().resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    goals = json.loads(Path(args.goals).read_text(encoding="utf-8"))

    rclpy.init()
    node = NavRegression(args)
    wait_until = time.monotonic() + 30.0
    while rclpy.ok() and "truth_world" not in node.latest and time.monotonic() < wait_until:
        rclpy.spin_once(node, timeout_sec=0.1)
    results = []
    try:
        for goal in goals:
            results.append(run_goal(node, goal, out_dir, args.wait_server))
    finally:
        for _ in range(30):
            rclpy.spin_once(node, timeout_sec=0.02)
    (out_dir / "nav_summary.json").write_text(
        json.dumps({"goals": results}, indent=2, ensure_ascii=False), encoding="utf-8")

    ok = [r for r in results if r.get("status") == "succeeded"]
    print(f"\n[nav] {len(ok)}/{len(results)} goals reported success")
    for r in results:
        if r.get("final_position_error") is not None:
            print(f"  {r['name']:<22} {r.get('status'):<10} "
                  f"err={r['final_position_error']:.3f} m  "
                  f"yaw={math.degrees(r.get('final_yaw_error', 0.0)):+.1f} deg")
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
