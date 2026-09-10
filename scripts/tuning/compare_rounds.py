#!/usr/bin/env python3
"""Compare metric sets from several tuning rounds against the acceptance targets.

Usage:
  compare_rounds.py <label>=<dir> [<label>=<dir> ...] [--json out.json]

Prints one block per round with the aggregates that matter for the chassis
acceptance criteria, highlights target violations, and (with --json) writes the
full comparison for the report.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
from pathlib import Path

# Engineering targets from the task prompt (initial goals, not official rules).
TARGETS = {
    "static_drift_max": 0.005,       # m over the 10 s static test
    "straight_1m_odom_error_max": 0.05,   # m per metre travelled
    "turn_90deg_odom_error_deg_max": 5.0,  # deg
    "speed_tracking_rel_error_max": 0.10,  # 10 %, absolute error below the floor
    "speed_tracking_abs_floor": 0.005,     # m/s or rad/s
    "stop_delay_max": 0.75,          # s, watchdog is 0.5 s
}


def load_round(path: Path) -> dict:
    rounds = {}
    for metrics_file in sorted(path.glob("*/metrics.json")):
        label = metrics_file.parent.name
        rounds[label] = json.loads(metrics_file.read_text(encoding="utf-8"))
    if not rounds and (path / "metrics.json").is_file():
        rounds[path.name] = json.loads((path / "metrics.json").read_text(encoding="utf-8"))
    return rounds


def by_prefix(metrics: list[dict], prefix: str) -> list[dict]:
    return [m for m in metrics if m.get("name", "").startswith(prefix) and not m.get("invalid")]


def load_csv_rows(path: Path) -> list[dict]:
    with path.open(newline="", encoding="utf-8") as fh:
        return list(csv.DictReader(fh))


def closed_loop_error(round_dir: Path, prefix: str) -> dict | None:
    """Closure error of a chained experiment group (same robot, no teleports)."""
    paths = sorted(p for p in round_dir.glob(f"{prefix}*.csv"))
    if len(paths) < 2:
        return None
    first_rows, last_rows = load_csv_rows(paths[0]), load_csv_rows(paths[-1])

    def pose(rows, which):
        row = rows[0] if which == "first" else rows[-1]
        return (float(row["truth_x"]), float(row["truth_y"]), float(row["truth_yaw"]))

    def opos(rows, which):
        row = rows[0] if which == "first" else rows[-1]
        return (float(row["odom_x"]), float(row["odom_y"]), float(row["odom_yaw"]))

    a, b = pose(first_rows, "first"), pose(last_rows, "last")
    oa, ob = opos(first_rows, "first"), opos(last_rows, "last")
    return {
        "segments": len(paths),
        "truth_translation_error": math.hypot(b[0] - a[0], b[1] - a[1]),
        "truth_yaw_error_deg": math.degrees(math.atan2(math.sin(b[2] - a[2]), math.cos(b[2] - a[2]))),
        "odom_translation_error": math.hypot(ob[0] - oa[0], ob[1] - oa[1]),
    }


def aggregate(label: str, metrics: list[dict], exclude: tuple[str, ...] = (),
              round_dir: Path | None = None, closed_loop_prefix: str = "") -> dict:
    excluded = [m["name"] for m in metrics if any(m.get("name", "").startswith(p) for p in exclude)]
    metrics = [m for m in metrics if m.get("name") not in excluded]
    result: dict = {"label": label, "experiments": len(metrics), "excluded": excluded}
    valid = [m for m in metrics if not m.get("invalid")]
    result["invalid"] = [m["name"] for m in metrics if m.get("invalid")]
    if round_dir is not None and closed_loop_prefix:
        closure = closed_loop_error(round_dir, closed_loop_prefix)
        if closure:
            result["closed_loop"] = closure

    static = by_prefix(valid, "static")
    if static:
        result["static_drift_max"] = max(m.get("static_drift") or 0.0 for m in static)
        result["static_z_range_max"] = max(m.get("truth_z_range") or 0.0 for m in static)

    # Keep the three motion classes separate: a combined vx+wz experiment is
    # neither a pure straight line nor a pure in-place turn, and mixing it into
    # the straight-line heading-drift statistic reports the intended arc
    # rotation as "drift".
    straight = [m for m in valid
                if abs(m.get("cmd_vx") or 0.0) > 1e-6 and abs(m.get("cmd_wz") or 0.0) < 1e-6]
    if straight:
        result["gain_vx_mean"] = statistics.mean(m["gain_vx"] for m in straight if m.get("gain_vx"))
        result["gain_vx_min"] = min(m["gain_vx"] for m in straight if m.get("gain_vx"))
        result["gain_vx_max"] = max(m["gain_vx"] for m in straight if m.get("gain_vx"))
        result["odom_scale_translation_mean"] = statistics.mean(
            m["odom_scale_translation"] for m in straight if m.get("odom_scale_translation")
        )
        result["heading_drift_max_deg"] = math.degrees(
            max(abs(m.get("heading_drift") or 0.0) for m in straight)
        )
        result["lateral_drift_max"] = max(abs(m.get("truth_left") or 0.0) for m in straight)
        # odom-vs-truth endpoint error normalised to one metre of travel
        per_metre = [
            (m.get("trans_error") or 0.0) / abs(m["truth_fwd"])
            for m in straight
            if abs(m.get("truth_fwd") or 0.0) > 0.05
        ]
        if per_metre:
            result["straight_odom_error_per_m"] = statistics.mean(per_metre)
            result["straight_odom_error_per_m_max"] = max(per_metre)

    turns = [m for m in valid
             if abs(m.get("cmd_wz") or 0.0) > 1e-6 and abs(m.get("cmd_vx") or 0.0) < 1e-6]
    arcs = [m for m in valid
            if abs(m.get("cmd_wz") or 0.0) > 1e-6 and abs(m.get("cmd_vx") or 0.0) > 1e-6]
    if arcs:
        result["arc_gain_vx_min"] = min(m["gain_vx"] for m in arcs if m.get("gain_vx"))
        result["arc_gain_wz_min"] = min(m["gain_wz"] for m in arcs if m.get("gain_wz"))
        result["arc_translation_error_max"] = max((m.get("trans_error") or 0.0) for m in arcs)
    if turns:
        result["gain_wz_min"] = min(m["gain_wz"] for m in turns if m.get("gain_wz"))
        result["gain_wz_max"] = max(m["gain_wz"] for m in turns if m.get("gain_wz"))
        result["odom_scale_rotation_mean"] = statistics.mean(
            m["odom_scale_rotation"] for m in turns if m.get("odom_scale_rotation")
        )
        # turn tests that are ~90 deg of true rotation
        nineties = [m for m in turns if abs(abs(m.get("d_yaw_truth") or 0.0) - math.pi / 2) < 0.35]
        if nineties:
            result["turn90_odom_error_deg_max"] = max(
                abs(math.degrees(m.get("yaw_error") or 0.0)) for m in nineties
            )
        result["turn_translation_error_max"] = max(
            (m.get("trans_error") or 0.0) for m in turns
        )

    stops = [m for m in valid if m.get("stop_delay") is not None]
    if stops:
        result["stop_delay_max"] = max(m["stop_delay"] for m in stops)
        result["stop_distance_max"] = max((m.get("stop_distance") or 0.0) for m in stops)
    return result


def check(agg: dict) -> list[str]:
    notes = []
    if agg.get("static_drift_max") is not None:
        ok = agg["static_drift_max"] <= TARGETS["static_drift_max"]
        notes.append(f"{'PASS' if ok else 'FAIL'} static drift {agg['static_drift_max'] * 1000:.2f} mm "
                     f"(<= {TARGETS['static_drift_max'] * 1000:.0f} mm)")
    if agg.get("straight_odom_error_per_m") is not None:
        ok = agg["straight_odom_error_per_m"] <= TARGETS["straight_1m_odom_error_max"]
        notes.append(f"{'PASS' if ok else 'FAIL'} straight odom error "
                     f"{agg['straight_odom_error_per_m'] * 100:.2f} cm/m "
                     f"(<= {TARGETS['straight_1m_odom_error_max'] * 100:.0f} cm/m)")
    if agg.get("turn90_odom_error_deg_max") is not None:
        ok = agg["turn90_odom_error_deg_max"] <= TARGETS["turn_90deg_odom_error_deg_max"]
        notes.append(f"{'PASS' if ok else 'FAIL'} 90 deg turn odom error "
                     f"{agg['turn90_odom_error_deg_max']:.2f} deg "
                     f"(<= {TARGETS['turn_90deg_odom_error_deg_max']:.0f} deg)")
    for key, axis in (("gain_vx_min", "v"), ("gain_vx_max", "v"), ("gain_wz_min", "w"), ("gain_wz_max", "w")):
        if agg.get(key) is not None:
            ok = abs(agg[key] - 1.0) <= TARGETS["speed_tracking_rel_error_max"]
            notes.append(f"{'PASS' if ok else 'FAIL'} tracking {key} = {agg[key]:.3f} "
                         f"(<= {TARGETS['speed_tracking_rel_error_max'] * 100:.0f} %)")
    if agg.get("stop_delay_max") is not None:
        ok = agg["stop_delay_max"] <= TARGETS["stop_delay_max"]
        notes.append(f"{'PASS' if ok else 'FAIL'} stop delay {agg['stop_delay_max']:.2f} s "
                     f"(<= {TARGETS['stop_delay_max']:.2f} s)")
    if agg.get("invalid"):
        notes.append(f"INVALID experiments: {', '.join(agg['invalid'])}")
    return notes


SHOW = [
    "gain_vx_mean", "gain_vx_min", "gain_vx_max",
    "gain_wz_min", "gain_wz_max",
    "odom_scale_translation_mean", "odom_scale_rotation_mean",
    "straight_odom_error_per_m", "straight_odom_error_per_m_max",
    "turn90_odom_error_deg_max", "turn_translation_error_max",
    "heading_drift_max_deg", "lateral_drift_max",
    "arc_gain_vx_min", "arc_gain_wz_min", "arc_translation_error_max",
    "stop_delay_max", "stop_distance_max", "static_drift_max",
]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("rounds", nargs="+", help="<label>=<dir>")
    parser.add_argument("--json", default="")
    parser.add_argument(
        "--exclude",
        default="",
        help="comma separated experiment-name prefixes to omit from the aggregate",
    )
    parser.add_argument(
        "--closed-loop-prefix",
        default="",
        help="prefix of a chained experiment group to score for closure",
    )
    args = parser.parse_args()
    exclude = tuple(x.strip() for x in args.exclude.split(",") if x.strip())

    aggregates = []
    for item in args.rounds:
        if "=" not in item:
            raise SystemExit(f"expected <label>=<dir>, got {item!r}")
        label, directory = item.split("=", 1)
        path = Path(directory).expanduser().resolve()
        found = load_round(path)
        if not found:
            print(f"[skip] {label}: no metrics.json under {path}")
            continue
        for sub_label, metrics in found.items():
            aggregates.append(
                aggregate(
                    sub_label if len(found) > 1 else label,
                    metrics,
                    exclude=exclude,
                    round_dir=path,
                    closed_loop_prefix=args.closed_loop_prefix,
                )
            )

    if not aggregates:
        return 2

    keys = [k for k in SHOW if any(agg.get(k) is not None for agg in aggregates)]
    width = max(len(k) for k in keys) + 2
    header = f"{'metric':<{width}}" + "".join(f"{agg['label']:>18}" for agg in aggregates)
    print(header)
    print("-" * len(header))
    for key in keys:
        row = f"{key:<{width}}"
        for agg in aggregates:
            value = agg.get(key)
            if isinstance(value, float):
                row += f"{value:>18.5f}"
            elif isinstance(value, int):
                row += f"{value:>18d}"
            else:
                row += f"{'-':>18}"
        print(row)

    if any(agg.get("closed_loop") for agg in aggregates):
        print()
        for agg in aggregates:
            cl = agg.get("closed_loop")
            if not cl:
                continue
            print(f"closed loop [{agg['label']}]: {cl['segments']} chained segments, "
                  f"truth closure {cl['truth_translation_error'] * 100:.2f} cm / "
                  f"{cl['truth_yaw_error_deg']:+.2f} deg, "
                  f"odom closure {cl['odom_translation_error'] * 100:.2f} cm")

    print()
    for agg in aggregates:
        print(f"== {agg['label']} ==")
        for note in check(agg):
            print(f"   {note}")

    if args.json:
        out = Path(args.json).expanduser()
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(
            json.dumps({"targets": TARGETS, "rounds": aggregates}, indent=2, ensure_ascii=False),
            encoding="utf-8",
        )
        print(f"\nwrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
