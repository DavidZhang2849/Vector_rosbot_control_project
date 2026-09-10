#!/usr/bin/env python3
"""Audit the yaw behaviour of the synthetic /scan during in-place rotation.

Background (measured, see the tuning report)
--------------------------------------------
``map_lidar`` builds every scan by raycasting the saved map from the Gazebo
ground-truth pose.  ``ros_gz_bridge`` stamps *every* transform on
``/gazebo/dynamic_pose`` with time 0, so ``map_lidar`` falls back to
"received now" and publishes the scan with its own tick time while carrying a
pose that may already be one ground-truth period old (~17 ms at ~59 Hz).  A
consumer therefore pairs the scan with TF/odometry at a slightly later time
than the pose the beams were cast from.

The audit separates the two effects that can rotate a scan, because they have
completely different fixes:

1. **Scan content error** - the yaw rotation needed to align the *received*
   scan with a raycast of the map from the ground-truth pose at the scan stamp.
   This is produced by ``map_lidar`` itself (pose staleness, laser extrinsic)
   and cannot be fixed by any controller multiplier.
2. **Odometry yaw error** - the accumulated difference between the unwrapped
   odom yaw and the unwrapped truth yaw, reported frame-independently.  A
   constant frame offset is expected and is absorbed by AMCL's ``map -> odom``;
   only its variation and its rate error matter.

Everything in the map frame uses the documented fixed ``map_world_origin``
transform.  The ground-truth origin is ``base_link``, which was verified to sit
at the wheel contact plane.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from PIL import Image
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener

CSV_FIELDS = [
    "t_sim", "stamp", "wz_cmd", "wz_odom", "wz_truth",
    "truth_map_x", "truth_map_y", "truth_map_yaw",
    "yaw_odom_laser", "yaw_truth_laser",
    "rms_scan_vs_truth_raycast", "bestfit_yaw_shift_deg",
    "matched_beams", "valid_ranges",
]


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def unwrap(values: list[float]) -> list[float]:
    if not values:
        return []
    out = [values[0]]
    offset = 0.0
    for previous, current in zip(values, values[1:]):
        delta = current - previous
        if delta > math.pi:
            offset -= 2.0 * math.pi
        elif delta < -math.pi:
            offset += 2.0 * math.pi
        out.append(current + offset)
    return out


class Occupancy:
    """Trinary occupancy grid with exactly map_lidar's occupied semantics."""

    def __init__(self, map_yaml: Path) -> None:
        meta = yaml.safe_load(map_yaml.read_text(encoding="utf-8"))
        image_path = map_yaml.parent / meta["image"]
        img = np.array(Image.open(image_path).convert("L"))
        self.H, self.W = img.shape
        self.res = float(meta["resolution"])
        self.origin = np.array(meta["origin"][:2], dtype=float)
        self.occupied = img == 0

    def raycast(self, x: float, y: float, yaw: float, samples: int,
                max_range: float, min_range: float) -> np.ndarray:
        angle_min, angle_max = -math.pi, math.pi
        inc = (angle_max - angle_min) / samples
        angles = yaw + angle_min + (np.arange(samples) + 0.5) * inc
        cosines, sines = np.cos(angles), np.sin(angles)
        ranges = np.full(samples, max_range, dtype=np.float32)
        active = np.ones(samples, dtype=bool)
        step = self.res * 0.5
        for distance in np.arange(step, max_range + step, step):
            columns = np.rint((x + distance * cosines - self.origin[0]) / self.res).astype(np.int32)
            rows = np.rint((y + distance * sines - self.origin[1]) / self.res).astype(np.int32)
            inside = (active & (rows >= 0) & (rows < self.H)
                      & (columns >= 0) & (columns < self.W))
            candidates = np.flatnonzero(inside)
            if candidates.size:
                hits = candidates[self.occupied[self.H - 1 - rows[candidates], columns[candidates]]]
                if hits.size:
                    ranges[hits] = max(min_range, float(distance))
                    active[hits] = False
                    if not np.any(active):
                        break
        return ranges


class ScanAudit(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("scan_yaw_audit",
                         parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.args = args
        self.map = Occupancy(Path(args.map_file))
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.truth: dict[int, tuple[float, float, float]] = {}
        self.odom: dict[int, tuple[float, float, float, float]] = {}
        self.wz_cmd = 0.0
        self.rows: list[dict] = []
        self.scan_count = 0
        self.skip_reasons: dict[str, int] = {}
        self.laser_offset = None
        self.laser_offset_error = None

        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        self.create_subscription(Twist, args.cmd_topic,
                                 lambda m: setattr(self, "wz_cmd", m.angular.z), 20)
        self.create_subscription(TFMessage, args.truth_topic, self._on_truth, 50)
        self.create_subscription(Odometry, args.odom_topic, self._on_odom, 20)
        self.create_subscription(
            LaserScan, "/scan", self._on_scan,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                       history=HistoryPolicy.KEEP_LAST))

    # --- inputs -----------------------------------------------------------
    def _on_truth(self, msg: TFMessage) -> None:
        # Every transform on this topic is stamped 0 (ros_gz_bridge), so the
        # only usable time base is the local receipt time on the sim clock.
        arrival = self.get_clock().now().nanoseconds
        for tf in msg.transforms:
            if tf.child_frame_id.lstrip("/") != self.args.robot_frame:
                continue
            ns = tf.header.stamp.sec * 1_000_000_000 + tf.header.stamp.nanosec
            self.truth[ns if ns else arrival] = (
                tf.transform.translation.x, tf.transform.translation.y,
                yaw_of(tf.transform.rotation))
        if len(self.truth) > 6000:
            for key in sorted(self.truth)[:2000]:
                self.truth.pop(key, None)

    def _on_odom(self, msg) -> None:
        ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        p = msg.pose.pose
        self.odom[ns] = (p.position.x, p.position.y, yaw_of(p.orientation),
                         msg.twist.twist.angular.z)
        if len(self.odom) > 6000:
            for key in sorted(self.odom)[:2000]:
                self.odom.pop(key, None)

    def _nearest(self, history: dict, stamp_ns: int, tol_ns: int):
        if stamp_ns in history:
            return history[stamp_ns], 0
        best, best_delta = None, None
        for key in history:
            delta = abs(key - stamp_ns)
            if best_delta is None or delta < best_delta:
                best, best_delta = key, delta
        if best is None or best_delta > tol_ns:
            return None, None
        return history[best], best_delta

    def laser_static(self):
        if self.laser_offset is None:
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.args.base_frame, "laser", Time()).transform
                self.laser_offset = (tf.translation.x, tf.translation.y,
                                     yaw_of(tf.rotation))
            except Exception as error:  # noqa: BLE001
                self.laser_offset_error = f"{type(error).__name__}: {error}"
                return None
        return self.laser_offset

    # --- scan handling ----------------------------------------------------
    def _on_scan(self, msg: LaserScan) -> None:
        self.scan_count += 1
        if self.args.every > 1 and self.scan_count % self.args.every:
            return
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        tol = int(self.args.sync_tolerance * 1e9)
        truth, _ = self._nearest(self.truth, stamp_ns, tol)
        odom, _ = self._nearest(self.odom, stamp_ns, tol)
        offset = self.laser_static()
        if truth is None or odom is None or offset is None:
            reason = ("missing_truth" if truth is None else
                      "missing_odom" if odom is None else "missing_laser_offset")
            self.skip_reasons[reason] = self.skip_reasons.get(reason, 0) + 1
            return

        ox, oy, oyaw = offset
        wx, wy, wyaw = truth                      # world frame (== base_link)
        dx, dy = wx - self.args.map_world_origin_x, wy - self.args.map_world_origin_y
        c = math.cos(self.args.map_world_origin_yaw)
        s = math.sin(self.args.map_world_origin_yaw)
        mx, my = c * dx + s * dy, -s * dx + c * dy
        myaw = wrap(wyaw - self.args.map_world_origin_yaw)

        lx = mx + math.cos(myaw) * ox - math.sin(myaw) * oy
        ly = my + math.sin(myaw) * ox + math.cos(myaw) * oy
        lyaw = wrap(myaw + oyaw)

        ranges = np.asarray(msg.ranges, dtype=np.float32)
        finite = np.isfinite(ranges)
        samples = ranges.size

        def rms(other):
            both = finite & (ranges < msg.range_max - 1e-3) & (other < msg.range_max - 1e-3)
            if np.count_nonzero(both) < 30:
                return float("nan"), int(np.count_nonzero(both))
            return (float(np.sqrt(np.mean((ranges[both] - other[both]) ** 2))),
                    int(np.count_nonzero(both)))

        rc = self.map.raycast(lx, ly, lyaw, samples, msg.range_max, msg.range_min)
        base_rms, matched = rms(rc)

        best_shift = float("nan")
        if self.args.bestfit:
            best_value = float("inf")
            for shift_deg in np.arange(-self.args.bestfit_range,
                                       self.args.bestfit_range + 1e-9,
                                       self.args.bestfit_step):
                candidate = self.map.raycast(lx, ly, wrap(lyaw + math.radians(shift_deg)),
                                             samples, msg.range_max, msg.range_min)
                value, _ = rms(candidate)
                if value == value and value < best_value:
                    best_value, best_shift = value, float(shift_deg)

        try:
            tf = self.tf_buffer.lookup_transform("odom", "laser", Time(nanoseconds=stamp_ns))
            tf_lyaw = yaw_of(tf.transform.rotation)
        except Exception:  # noqa: BLE001
            tf_lyaw = float("nan")

        self.rows.append({
            "t_sim": f"{self.get_clock().now().nanoseconds / 1e9:.6f}",
            "stamp": f"{stamp_ns / 1e9:.6f}",
            "wz_cmd": f"{self.wz_cmd:.5f}",
            "wz_odom": f"{odom[3]:.5f}",
            "wz_truth": "",
            "truth_map_x": f"{mx:.6f}",
            "truth_map_y": f"{my:.6f}",
            "truth_map_yaw": f"{myaw:.6f}",
            "yaw_odom_laser": f"{wrap(odom[2] + oyaw):.6f}",
            "yaw_truth_laser": f"{lyaw:.6f}",
            "rms_scan_vs_truth_raycast": f"{base_rms:.6f}",
            "bestfit_yaw_shift_deg": f"{best_shift:.3f}" if best_shift == best_shift else "",
            "matched_beams": matched,
            "valid_ranges": int(np.count_nonzero(finite)),
        })


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--duration", type=float, default=60.0, help="sim seconds")
    parser.add_argument("--map-file", required=True)
    parser.add_argument("--truth-topic", default="/gazebo/dynamic_pose")
    parser.add_argument("--odom-topic", default="/odometry/wheels")
    parser.add_argument("--cmd-topic", default="/cmd_vel")
    parser.add_argument("--robot-frame", default="rosbot")
    parser.add_argument("--base-frame", default="base_link")
    parser.add_argument("--map-world-origin-x", type=float, default=-1.0)
    parser.add_argument("--map-world-origin-y", type=float, default=-2.0)
    parser.add_argument("--map-world-origin-yaw", type=float, default=0.0)
    parser.add_argument("--sync-tolerance", type=float, default=0.05)
    parser.add_argument("--every", type=int, default=1)
    parser.add_argument("--bestfit", action="store_true")
    parser.add_argument("--bestfit-range", type=float, default=6.0)
    parser.add_argument("--bestfit-step", type=float, default=0.5)
    args = parser.parse_args()

    out_dir = Path(args.out_dir).expanduser().resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = ScanAudit(args)
    start_sim, deadline = None, None
    wall_deadline = time.monotonic() + args.duration * 3.0 + 60.0
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)
        now = node.get_clock().now().nanoseconds
        if start_sim is None and now:
            start_sim = now
            deadline = start_sim + int(args.duration * 1e9)
        if deadline and now >= deadline:
            break
        if time.monotonic() > wall_deadline:
            print("[scan_audit] wall-clock guard hit")
            break

    stamps = [float(row["stamp"]) for row in node.rows]
    truth_yaw = [float(row["truth_map_yaw"]) for row in node.rows]
    odom_yaw = [float(row["yaw_odom_laser"]) for row in node.rows]
    ut, uo = unwrap(truth_yaw), unwrap(odom_yaw)
    for i in range(len(node.rows)):
        lo, hi = max(0, i - 1), min(len(node.rows) - 1, i + 1)
        dt = stamps[hi] - stamps[lo]
        node.rows[i]["wz_truth"] = f"{(ut[hi] - ut[lo]) / dt:.5f}" if dt > 1e-9 else ""

    csv_path = out_dir / "scan_yaw_audit.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=CSV_FIELDS)
        writer.writeheader()
        writer.writerows(node.rows)

    def column(name):
        values = []
        for row in node.rows:
            value = row.get(name)
            if value not in ("", None):
                try:
                    values.append(float(value))
                except ValueError:
                    pass
        return values

    def stats(values):
        if not values:
            return None
        arr = np.asarray(values)
        return {"n": int(arr.size), "mean": float(arr.mean()),
                "abs_mean": float(np.abs(arr).mean()),
                "abs_max": float(np.abs(arr).max()),
                "p95_abs": float(np.percentile(np.abs(arr), 95))}

    odom_yaw_error = [o - t for o, t in zip(uo, ut)]
    rates = column("wz_truth")
    shifts = column("bestfit_yaw_shift_deg")
    summary = {
        "scans_received": node.scan_count,
        "scans_analysed": len(node.rows),
        "skip_reasons": node.skip_reasons,
        "laser_base_to_laser_offset": node.laser_offset,
        "laser_offset_last_error": node.laser_offset_error,
        "duration_sim": args.duration,
        "metrics": {
            name: stats(column(name))
            for name in ("rms_scan_vs_truth_raycast", "bestfit_yaw_shift_deg",
                         "wz_truth", "wz_odom")
        },
        "odometry_yaw": {
            "rotation_span_truth_deg": math.degrees(ut[-1] - ut[0]) if ut else None,
            "rotation_span_odom_deg": math.degrees(uo[-1] - uo[0]) if uo else None,
            "scale_odom_over_truth": ((uo[-1] - uo[0]) / (ut[-1] - ut[0])
                                      if ut and abs(ut[-1] - ut[0]) > 1e-6 else None),
            "error_offset_deg": math.degrees(odom_yaw_error[0]) if odom_yaw_error else None,
            "error_drift_deg": (math.degrees(odom_yaw_error[-1] - odom_yaw_error[0])
                                if odom_yaw_error else None),
            "error_drift_abs_max_deg": (math.degrees(
                max(abs(v - odom_yaw_error[0]) for v in odom_yaw_error))
                if odom_yaw_error else None),
        },
        "bestfit_vs_rotation_rate": None,
    }
    if shifts and rates and len(shifts) == len(rates):
        shift_arr, rate_arr = np.asarray(shifts), np.asarray(rates)
        mask = np.abs(rate_arr) > 0.05
        if np.count_nonzero(mask) > 10:
            summary["bestfit_vs_rotation_rate"] = {
                "corr_shift_vs_rate": float(np.corrcoef(shift_arr[mask], rate_arr[mask])[0, 1]),
                "mean_shift_deg_while_rotating": float(shift_arr[mask].mean()),
                "abs_mean_shift_deg_while_rotating": float(np.abs(shift_arr[mask]).mean()),
            }
    (out_dir / "scan_yaw_audit_summary.json").write_text(
        json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
