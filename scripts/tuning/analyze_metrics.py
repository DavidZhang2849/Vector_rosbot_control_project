#!/usr/bin/env python3
"""Turn chassis experiment CSVs into the metrics used to accept a candidate.

Inputs are the per-experiment CSVs written by ``base_experiment.py`` (plus the
matching ``experiment_summary.json`` when present).  Outputs a ``metrics.json``,
a flat ``metrics.csv`` and a human-readable table.

Conventions
-----------
* Odom and truth trajectories are compared after SE(2) alignment at the first
  sample of the run phase, so wheel odometry that starts at an arbitrary origin
  is still comparable.
* Truth velocities are finite differences of the Gazebo pose and are rotated
  into the robot's instantaneous heading frame.
* Angle errors are wrapped; accumulated rotation uses an unwrapped yaw.
* Missing or stale channels mark the experiment ``invalid`` instead of being
  counted as a zero error.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
from typing import Any

PHASE_RUN = ":run"
PHASE_STOP = ":stop"


def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def fnum(value: Any) -> float | None:
    if value is None or value == "":
        return None
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def load_csv(path: Path) -> list[dict[str, float | str | None]]:
    rows: list[dict[str, float | str | None]] = []
    with path.open(newline="", encoding="utf-8") as handle:
        for raw in csv.DictReader(handle):
            rows.append({key: value for key, value in raw.items()})
    return rows


def unwrap_series(values: list[float]) -> list[float]:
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


def truth_velocity(rows: list[dict], index: int) -> tuple[float, float, float]:
    """World-frame linear velocity and yaw rate at ``index`` (central difference)."""
    lo = max(0, index - 1)
    hi = min(len(rows) - 1, index + 1)
    dt = (fnum(rows[hi]["t_sim"]) or 0.0) - (fnum(rows[lo]["t_sim"]) or 0.0)
    if dt <= 1e-9:
        return 0.0, 0.0, 0.0
    x0, y0 = fnum(rows[lo]["truth_x"]), fnum(rows[lo]["truth_y"])
    x1, y1 = fnum(rows[hi]["truth_x"]), fnum(rows[hi]["truth_y"])
    h0, h1 = fnum(rows[lo]["truth_yaw"]), fnum(rows[hi]["truth_yaw"])
    if None in (x0, y0, x1, y1, h0, h1):
        return 0.0, 0.0, 0.0
    return (x1 - x0) / dt, (y1 - y0) / dt, wrap(h1 - h0) / dt


def analyse_experiment(path: Path) -> dict[str, Any]:
    rows = load_csv(path)
    name = path.stem
    result: dict[str, Any] = {"name": name, "csv": str(path), "rows": len(rows)}
    if len(rows) < 20:
        result["invalid"] = "too_few_rows"
        return result

    run = [i for i, row in enumerate(rows) if str(row.get("phase", "")).endswith(PHASE_RUN)]
    stop = [i for i, row in enumerate(rows) if str(row.get("phase", "")).endswith(PHASE_STOP)]
    if not run:
        result["invalid"] = "no_run_phase"
        return result
    run_start, run_end = run[0], run[-1]
    t_run_start = fnum(rows[run_start]["t_sim"]) or 0.0
    t_run_end = fnum(rows[run_end]["t_sim"]) or 0.0

    have_truth = all(
        fnum(rows[i][key]) is not None
        for i in (run_start, run_end)
        for key in ("truth_x", "truth_y", "truth_yaw")
    )
    have_odom = all(
        fnum(rows[i][key]) is not None
        for i in (run_start, run_end)
        for key in ("odom_x", "odom_y", "odom_yaw")
    )
    if not have_truth:
        result["invalid"] = "missing_ground_truth"
        return result
    if not have_odom:
        result["invalid"] = "missing_wheel_odometry"
        return result

    # --- commanded input over the run phase (what the driver really received)
    cmd_samples: list[tuple[float, float, float, float]] = []
    for i in run:
        t = fnum(rows[i]["t_sim"])
        vx, vy, wz = (fnum(rows[i][f"cmd_{axis}"]) for axis in "xyz")
        if t is None:
            continue
        cmd_samples.append((t, vx or 0.0, vy or 0.0, wz or 0.0))
    if not cmd_samples:
        result["invalid"] = "no_cmd_vel_samples"
        return result
    result["cmd_samples"] = len(cmd_samples)

    # steady window: skip the acceleration transient
    transient = min(1.5, max(0.5, 0.3 * (t_run_end - t_run_start)))
    steady = [s for s in cmd_samples if s[0] >= t_run_start + transient] or cmd_samples
    result["cmd_vx"] = sum(s[1] for s in steady) / len(steady)
    result["cmd_vy"] = sum(s[2] for s in steady) / len(steady)
    result["cmd_wz"] = sum(s[3] for s in steady) / len(steady)

    # --- measured steady-state velocity from Gazebo truth
    truth_steady: list[tuple[float, float, float]] = []
    odom_steady: list[tuple[float, float, float]] = []
    for i in run:
        t = fnum(rows[i]["t_sim"]) or 0.0
        if t < t_run_start + transient:
            continue
        vx_w, vy_w, wz = truth_velocity(rows, i)
        yaw = fnum(rows[i]["truth_yaw"])
        if yaw is None:
            continue
        truth_steady.append(
            (math.cos(yaw) * vx_w + math.sin(yaw) * vy_w,
             -math.sin(yaw) * vx_w + math.cos(yaw) * vy_w,
             wz)
        )
        ovx, ovy, owz = (fnum(rows[i][f"odom_{axis}"]) for axis in ("vx", "vy", "wz"))
        odom_steady.append((ovx or 0.0, ovy or 0.0, owz or 0.0))

    if not truth_steady:
        result["invalid"] = "no_steady_truth_samples"
        return result
    result["truth_vx"] = sum(s[0] for s in truth_steady) / len(truth_steady)
    result["truth_vy"] = sum(s[1] for s in truth_steady) / len(truth_steady)
    result["truth_wz"] = sum(s[2] for s in truth_steady) / len(truth_steady)
    if odom_steady:
        result["odom_vx"] = sum(s[0] for s in odom_steady) / len(odom_steady)
        result["odom_vy"] = sum(s[1] for s in odom_steady) / len(odom_steady)
        result["odom_wz"] = sum(s[2] for s in odom_steady) / len(odom_steady)

    # --- displacement between run start and the end of the stop phase
    end = stop[-1] if stop else run_end
    t_end = fnum(rows[end]["t_sim"]) or 0.0
    result["t_run"] = t_run_end - t_run_start
    result["t_total"] = t_end - t_run_start

    tx0, ty0, th0 = (fnum(rows[run_start][key]) for key in ("truth_x", "truth_y", "truth_yaw"))
    tx1, ty1, th1 = (fnum(rows[end][key]) for key in ("truth_x", "truth_y", "truth_yaw"))
    ox0, oy0, oh0 = (fnum(rows[run_start][key]) for key in ("odom_x", "odom_y", "odom_yaw"))
    ox1, oy1, oh1 = (fnum(rows[end][key]) for key in ("odom_x", "odom_y", "odom_yaw"))

    # Unwrap the whole window, not just the endpoints: a 180/360 deg test
    # crosses +-pi several times and endpoint-only unwrapping silently wraps.
    truth_yaws: list[float] = []
    odom_yaws: list[float] = []
    for i in range(run_start, end + 1):
        ty = fnum(rows[i]["truth_yaw"])
        oy = fnum(rows[i]["odom_yaw"])
        if ty is not None:
            truth_yaws.append(ty)
        if oy is not None:
            odom_yaws.append(oy)
    if len(truth_yaws) < 2 or len(odom_yaws) < 2:
        result["invalid"] = "yaw_series_too_short"
        return result
    yaw_t = unwrap_series(truth_yaws)
    yaw_o = unwrap_series(odom_yaws)
    result["d_yaw_truth"] = yaw_t[-1] - yaw_t[0]
    result["d_yaw_odom"] = yaw_o[-1] - yaw_o[0]
    result["yaw_error"] = wrap(result["d_yaw_odom"] - result["d_yaw_truth"])

    dx_t, dy_t = tx1 - tx0, ty1 - ty0
    dx_o, dy_o = ox1 - ox0, oy1 - oy0
    # express both in the start-heading frame (SE(2) alignment)
    c_t, s_t = math.cos(th0), math.sin(th0)
    result["truth_fwd"] = c_t * dx_t + s_t * dy_t
    result["truth_left"] = -s_t * dx_t + c_t * dy_t
    c_o, s_o = math.cos(oh0), math.sin(oh0)
    ofwd = c_o * dx_o + s_o * dy_o
    oleft = -s_o * dx_o + c_o * dy_o
    result["odom_fwd"] = ofwd
    result["odom_left"] = oleft
    result["trans_error"] = math.hypot(ofwd - result["truth_fwd"], oleft - result["truth_left"])
    result["heading_drift"] = wrap(result["d_yaw_truth"])

    # --- gains
    if abs(result["cmd_vx"]) > 1e-6:
        result["gain_vx"] = result["truth_vx"] / result["cmd_vx"]
        result["odom_vx_over_truth_vx"] = result.get("odom_vx", 0.0) / result["truth_vx"] if abs(result["truth_vx"]) > 1e-6 else None
    if abs(result["cmd_wz"]) > 1e-6:
        result["gain_wz"] = result["truth_wz"] / result["cmd_wz"]
    if abs(result["truth_fwd"]) > 1e-4:
        result["odom_scale_translation"] = ofwd / result["truth_fwd"]
    if abs(result["d_yaw_truth"]) > 1e-4:
        result["odom_scale_rotation"] = result["d_yaw_odom"] / result["d_yaw_truth"]

    # commanded travel (integral of the *actual* /cmd_vel) for a scale check
    cmd_int_vx = 0.0
    cmd_int_wz = 0.0
    for (t_a, vx_a, _, wz_a), (t_b, _, _, _) in zip(cmd_samples, cmd_samples[1:]):
        dt = t_b - t_a
        cmd_int_vx += vx_a * dt
        cmd_int_wz += wz_a * dt
    result["cmd_integral_vx"] = cmd_int_vx
    result["cmd_integral_wz"] = cmd_int_wz
    if abs(cmd_int_vx) > 1e-4:
        result["truth_over_cmd_vx"] = result["truth_fwd"] / cmd_int_vx
    if abs(cmd_int_wz) > 1e-4:
        result["truth_over_cmd_wz"] = result["d_yaw_truth"] / cmd_int_wz

    # --- stopping behaviour, measured from truth speed
    if stop:
        speeds: list[tuple[float, float]] = []
        for i in stop:
            vx_w, vy_w, _ = truth_velocity(rows, i)
            speeds.append((fnum(rows[i]["t_sim"]) or 0.0, math.hypot(vx_w, vy_w)))
        peak = max((s for _, s in speeds), default=0.0)
        threshold = max(0.01, 0.05 * peak)
        t_stop_cmd = t_run_end
        zero_time = next((t for t, s in speeds if s <= threshold), None)
        if zero_time is not None:
            result["stop_delay"] = zero_time - t_stop_cmd
            x_at = None
            for i in stop:
                t = fnum(rows[i]["t_sim"]) or 0.0
                if t >= zero_time:
                    x_at = (fnum(rows[i]["truth_x"]), fnum(rows[i]["truth_y"]))
                    break
            x0 = (fnum(rows[run_end]["truth_x"]), fnum(rows[run_end]["truth_y"]))
            if x_at and None not in x_at and None not in x0:
                result["stop_distance"] = math.hypot(x_at[0] - x0[0], x_at[1] - x0[1])
        else:
            result["stop_delay"] = None
            result["residual_speed"] = speeds[-1][1] if speeds else None
        result["peak_speed"] = peak

    # --- stability / sanity
    zs = [fnum(rows[i]["truth_z"]) for i in range(len(rows))]
    zs = [z for z in zs if z is not None]
    if zs:
        result["truth_z_min"] = min(zs)
        result["truth_z_max"] = max(zs)
        result["truth_z_range"] = max(zs) - min(zs)

    roll_pitch_source = result.get("truth_z_range")
    if roll_pitch_source is not None and roll_pitch_source > 0.05:
        result.setdefault("warnings", []).append("vertical_motion_suspicious")

    # static drift
    if name.startswith("static"):
        xs = [(fnum(rows[i]["truth_x"]), fnum(rows[i]["truth_y"])) for i in range(len(rows))]
        xs = [(x, y) for x, y in xs if x is not None and y is not None]
        if xs:
            result["static_drift"] = max(
                math.hypot(x - xs[0][0], y - xs[0][1]) for x, y in xs
            )
    return result


def fmt(value: Any, digits: int = 4) -> str:
    if value is None:
        return "-"
    if isinstance(value, float):
        if math.isnan(value):
            return "nan"
        return f"{value:.{digits}f}"
    return str(value)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input_dir")
    parser.add_argument("--out", default="", help="output directory (default: input dir)")
    parser.add_argument("--quiet", action="store_true")
    args = parser.parse_args()

    in_dir = Path(args.input_dir).expanduser().resolve()
    out_dir = Path(args.out).expanduser().resolve() if args.out else in_dir
    out_dir.mkdir(parents=True, exist_ok=True)

    csvs = sorted(p for p in in_dir.glob("*.csv") if p.name != "metrics.csv")
    if not csvs:
        print(f"no experiment CSVs in {in_dir}")
        return 2

    metrics = [analyse_experiment(path) for path in csvs]
    (out_dir / "metrics.json").write_text(
        json.dumps(metrics, indent=2, ensure_ascii=False), encoding="utf-8"
    )

    columns = [
        "name",
        "invalid",
        "cmd_vx",
        "truth_vx",
        "gain_vx",
        "cmd_wz",
        "truth_wz",
        "gain_wz",
        "truth_over_cmd_wz",
        "odom_scale_rotation",
        "truth_fwd",
        "odom_fwd",
        "odom_scale_translation",
        "trans_error",
        "d_yaw_truth",
        "d_yaw_odom",
        "yaw_error",
        "heading_drift",
        "stop_delay",
        "stop_distance",
        "static_drift",
        "truth_z_range",
    ]
    with (out_dir / "metrics.csv").open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=columns, extrasaction="ignore")
        writer.writeheader()
        for item in metrics:
            writer.writerow({key: item.get(key, "") for key in columns})

    if not args.quiet:
        header = (
            f"{'experiment':<16}{'cmd_vx':>8}{'tru_vx':>8}{'gain_vx':>8}"
            f"{'cmd_wz':>8}{'tru_wz':>8}{'gain_wz':>8}"
            f"{'fwd_tru':>9}{'fwd_odo':>9}{'odom_scl':>9}{'trans_err':>10}"
            f"{'dyaw_tru':>9}{'dyaw_odo':>9}{'yaw_err':>9}{'odom_rot':>9}"
            f"{'stop_dt':>8}{'stop_d':>8}"
        )
        print(header)
        print("-" * len(header))
        for item in metrics:
            if item.get("invalid"):
                print(f"{item['name']:<16}INVALID: {item['invalid']}")
                continue
            print(
                f"{item['name']:<16}"
                f"{fmt(item.get('cmd_vx'), 3):>8}"
                f"{fmt(item.get('truth_vx'), 3):>8}"
                f"{fmt(item.get('gain_vx'), 3):>8}"
                f"{fmt(item.get('cmd_wz'), 3):>8}"
                f"{fmt(item.get('truth_wz'), 3):>8}"
                f"{fmt(item.get('gain_wz'), 3):>8}"
                f"{fmt(item.get('truth_fwd'), 4):>9}"
                f"{fmt(item.get('odom_fwd'), 4):>9}"
                f"{fmt(item.get('odom_scale_translation'), 3):>9}"
                f"{fmt(item.get('trans_error'), 4):>10}"
                f"{fmt(item.get('d_yaw_truth'), 3):>9}"
                f"{fmt(item.get('d_yaw_odom'), 3):>9}"
                f"{fmt(item.get('yaw_error'), 3):>9}"
                f"{fmt(item.get('odom_scale_rotation'), 3):>9}"
                f"{fmt(item.get('stop_delay'), 2):>8}"
                f"{fmt(item.get('stop_distance'), 3):>8}"
            )
    print(f"\nwrote {out_dir / 'metrics.json'} and {out_dir / 'metrics.csv'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
