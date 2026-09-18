"""Validate configured map corners with the official local scorer.

This is an offline preflight utility only. It does not run in the competition
launch and does not read a Gazebo world or object positions.
"""

import argparse
import importlib.util
import json
from pathlib import Path

from .corner_publisher import load_corner_file


def load_scorer(path: Path):
    if not path.is_file():
        raise ValueError(f"Official scorer does not exist: {path}")
    spec = importlib.util.spec_from_file_location("official_score_submission", path)
    if spec is None or spec.loader is None:
        raise ValueError(f"Cannot import official scorer: {path}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    if not hasattr(module, "calibrate"):
        raise ValueError(f"Scorer has no calibrate() function: {path}")
    return module


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scorer", required=True, type=Path)
    parser.add_argument("--corners", required=True, type=Path)
    parser.add_argument("--threshold", type=float, default=0.15)
    parser.add_argument(
        "--point",
        nargs=2,
        type=float,
        action="append",
        metavar=("MAP_X", "MAP_Y"),
        help="Also print the scorer-transformed world coordinate for a map point.",
    )
    args = parser.parse_args(argv)

    frame_id, corners = load_corner_file(args.corners)
    scorer = load_scorer(args.scorer)
    transform, report = scorer.calibrate(corners, args.threshold)
    output = {"valid": True, "frame_id": frame_id, "calibration": report}
    if args.point:
        output["points"] = [
            {
                "map": {"x": point[0], "y": point[1]},
                "gazebo_world": dict(zip(("x", "y"), transform(tuple(point)))),
            }
            for point in args.point
        ]
    print(json.dumps(output, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
