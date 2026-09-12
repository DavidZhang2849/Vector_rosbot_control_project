#!/usr/bin/env python3
"""Identify the effective wheel radius and half-separation from experiment CSVs.

Model
-----
For this controller the commanded wheel pattern is::

    S_cmd = -fl + fr - rl + rr = 4 * L_cmd * wz / R_cmd      (rotation)
    M_cmd = (fl + fr + rl + rr) / 4 = vx / R_cmd             (translation)

with ``R_cmd = wheel_radius_multiplier * wheel_radius`` and
``L_cmd = (wheel_separation_x*mult_x + wheel_separation_y*mult_y) / 2``.
The joints track that pattern with a small factor ``n``; the *actual* pattern
``S``/``M`` is what both the physics and the wheel odometry see.

The robot itself is described by two empirical constants only::

    v_true = A_v * M                (metres of travel per radian of wheel spin)
    w_true = A_w * S                (yaw per unit of the rotation pattern)

``A_v`` is the effective rolling radius and ``A_w = A_v / (4 * L_eff)`` with
``L_eff`` the effective half-separation.  Odometry matches ground truth exactly
when the controller's model equals the physical one::

    R_cmd == A_v                ->  wheel_radius_multiplier* = A_v / wheel_radius
    L_cmd == A_v / (4 * A_w)    ->  separation multiplier*  = L_eff / 0.44

The script reports A_v, A_w, the implied R_eff/L_eff, the measured joint
tracking factor n, and the resulting candidate multipliers.  Only the steady
part of each experiment is used, and experiments with missing truth or joints
are reported as skipped instead of silently contributing zeros.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
from pathlib import Path


def fnum(value):
    if value in (None, ""):
        return None
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def load(path: Path) -> list[dict]:
    return list(csv.DictReader(path.open(newline="", encoding="utf-8")))


def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def truth_velocity(rows: list[dict], index: int) -> tuple[float, float, float]:
    lo, hi = max(0, index - 1), min(len(rows) - 1, index + 1)
    dt = (fnum(rows[hi]["t_sim"]) or 0.0) - (fnum(rows[lo]["t_sim"]) or 0.0)
    if dt <= 1e-9:
        return 0.0, 0.0, 0.0
    x0, y0 = fnum(rows[lo]["truth_x"]), fnum(rows[lo]["truth_y"])
    x1, y1 = fnum(rows[hi]["truth_x"]), fnum(rows[hi]["truth_y"])
    h0, h1 = fnum(rows[lo]["truth_yaw"]), fnum(rows[hi]["truth_yaw"])
    if None in (x0, y0, x1, y1, h0, h1):
        return 0.0, 0.0, 0.0
    return (x1 - x0) / dt, (y1 - y0) / dt, wrap(h1 - h0) / dt


def identify(path: Path, transient: float = 1.0) -> dict:
    rows = load(path)
    run = [i for i, r in enumerate(rows) if str(r.get("phase", "")).endswith(":run")]
    if len(run) < 20:
        return {"name": path.stem, "skipped": "no_run_phase"}
    t0 = fnum(rows[run[0]]["t_sim"]) or 0.0
    steady = [i for i in run if (fnum(rows[i]["t_sim"]) or 0.0) >= t0 + transient]
    if len(steady) < 10:
        steady = run

    joints, truth_vx, truth_wz, cmd_vx, cmd_wz = [], [], [], [], []
    for i in steady:
        fl, fr = fnum(rows[i]["fl_vel"]), fnum(rows[i]["fr_vel"])
        rl, rr = fnum(rows[i]["rl_vel"]), fnum(rows[i]["rr_vel"])
        if None in (fl, fr, rl, rr):
            continue
        vx_w, vy_w, wz = truth_velocity(rows, i)
        yaw = fnum(rows[i]["truth_yaw"])
        if yaw is None:
            continue
        joints.append((fl, fr, rl, rr))
        truth_vx.append(math.cos(yaw) * vx_w + math.sin(yaw) * vy_w)
        truth_wz.append(wz)
        cmd_vx.append(fnum(rows[i]["cmd_x"]) or 0.0)
        cmd_wz.append(fnum(rows[i]["cmd_z"]) or 0.0)
    if len(joints) < 10:
        return {"name": path.stem, "skipped": "not_enough_steady_samples"}

    mean = lambda values: statistics.mean(values)  # noqa: E731
    mean_fl, mean_fr, mean_rl, mean_rr = (mean([j[k] for j in joints]) for k in range(4))
    m_translation = (mean_fl + mean_fr + mean_rl + mean_rr) / 4.0
    s_rotation = -mean_fl + mean_fr - mean_rl + mean_rr
    result = {
        "name": path.stem,
        "cmd_vx": mean(cmd_vx),
        "cmd_wz": mean(cmd_wz),
        "wheel_mean": m_translation,
        "wheel_pattern": s_rotation,
        "truth_vx": mean(truth_vx),
        "truth_wz": mean(truth_wz),
        "samples": len(joints),
    }
    if abs(m_translation) > 1e-6:
        result["A_v"] = result["truth_vx"] / m_translation
    if abs(s_rotation) > 1e-6:
        result["A_w"] = result["truth_wz"] / s_rotation
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input_dir")
    parser.add_argument("--wheel-radius", type=float, default=0.094)
    parser.add_argument("--separation-sum", type=float, default=0.880,
                        help="wheel_separation_x + wheel_separation_y")
    parser.add_argument("--out", default="")
    args = parser.parse_args()

    in_dir = Path(args.input_dir).expanduser().resolve()
    csvs = sorted(p for p in in_dir.glob("*.csv") if p.name not in ("metrics.csv",))
    results = [identify(path) for path in csvs]

    straight = [r for r in results if r.get("A_v") and abs(r["wheel_pattern"]) < 1e-6]
    rotation = [r for r in results if r.get("A_w") and abs(r["wheel_mean"]) < 1e-6]

    print(f"{'experiment':<18}{'wheel_mean':>11}{'pattern':>10}{'truth_vx':>10}{'truth_wz':>10}{'A_v':>9}{'A_w':>9}")
    for r in results:
        if r.get("skipped"):
            print(f"{r['name']:<18}SKIPPED: {r['skipped']}")
            continue
        def fmt(key, digits=5):
            value = r.get(key)
            return f"{value:.{digits}f}" if isinstance(value, float) else "-"
        print(
            f"{r['name']:<18}{fmt('wheel_mean'):>11}{fmt('wheel_pattern'):>10}"
            f"{fmt('truth_vx'):>10}{fmt('truth_wz'):>10}{fmt('A_v'):>9}{fmt('A_w'):>9}"
        )

    summary: dict = {}
    if straight:
        a_v = statistics.mean(r["A_v"] for r in straight)
        spread = max(r["A_v"] for r in straight) - min(r["A_v"] for r in straight)
        summary["A_v"] = a_v
        summary["A_v_spread"] = spread
        summary["R_eff"] = a_v
        summary["wheel_radius_multiplier"] = a_v / args.wheel_radius
        # joint tracking factor n: actual wheel speed / commanded wheel speed
        ns = []
        for r in straight:
            cmd = r["cmd_vx"]
            if abs(cmd) > 1e-6:
                ns.append(r["wheel_mean"] * args.wheel_radius / cmd)
        if ns:
            summary["joint_tracking_n"] = statistics.mean(ns)
    if rotation:
        a_w = statistics.mean(r["A_w"] for r in rotation)
        summary["A_w"] = a_w
        summary["A_w_spread"] = max(r["A_w"] for r in rotation) - min(r["A_w"] for r in rotation)
        if summary.get("A_v"):
            l_eff = summary["A_v"] / (4.0 * a_w)
            summary["L_eff"] = l_eff
            summary["separation_multiplier"] = l_eff / (args.separation_sum / 2.0)

    print()
    for key, value in summary.items():
        print(f"{key:32s} {value:.6f}")

    if args.out:
        out = Path(args.out).expanduser()
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(
            json.dumps({"per_experiment": results, "summary": summary}, indent=2, ensure_ascii=False),
            encoding="utf-8",
        )
        print(f"\nwrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
