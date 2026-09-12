#!/usr/bin/env python3
"""Report free/occupied clearance of a ROS map around candidate test poses.

Reads a PGM + YAML map pair directly (no PIL/numpy dependency) using the same
semantics as ``map_lidar``: a pixel is an obstacle when it is darker than the
occupied threshold, and the image origin is the lower-left corner of the map.

Used to pick chassis-test start poses that really are in open space before any
motion command is sent, so the robot never drives into a wall to collect data.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path


def read_pgm(path: Path) -> tuple[int, int, bytes]:
    data = path.read_bytes()
    fields: list[bytes] = []
    index = 0
    while len(fields) < 4 and index < len(data):
        # skip whitespace
        while index < len(data) and data[index : index + 1].isspace():
            index += 1
        if data[index : index + 1] == b"#":
            while index < len(data) and data[index : index + 1] != b"\n":
                index += 1
            continue
        start = index
        while index < len(data) and not data[index : index + 1].isspace():
            index += 1
        fields.append(data[start:index])
    magic, width, height, maxval = fields[0], int(fields[1]), int(fields[2]), int(fields[3])
    if magic != b"P5":
        raise ValueError(f"only binary PGM (P5) supported, got {magic!r}")
    if maxval > 255:
        raise ValueError("only 8-bit PGM supported")
    index += 1  # single whitespace after maxval
    pixels = data[index : index + width * height]
    if len(pixels) != width * height:
        raise ValueError("truncated PGM payload")
    return width, height, pixels


def read_yaml_scalars(path: Path) -> dict:
    result: dict = {}
    for raw in path.read_text(encoding="utf-8").splitlines():
        line = raw.split("#", 1)[0].strip()
        if not line or ":" not in line:
            continue
        key, value = line.split(":", 1)
        value = value.strip()
        if value.startswith("[") and value.endswith("]"):
            result[key.strip()] = [
                float(v) for v in value[1:-1].replace(",", " ").split()
            ]
        else:
            try:
                result[key.strip()] = float(value)
            except ValueError:
                result[key.strip()] = value
    return result


class Occupancy:
    def __init__(self, pgm: Path, yaml_path: Path) -> None:
        self.width, self.height, self.pixels = read_pgm(pgm)
        meta = read_yaml_scalars(yaml_path)
        self.resolution = float(meta["resolution"])
        origin = meta.get("origin", [0.0, 0.0, 0.0])
        self.origin_x = float(origin[0])
        self.origin_y = float(origin[1])
        self.negate = int(meta.get("negate", 0))
        self.occupied_thresh = float(meta.get("occupied_thresh", 0.9))
        self.free_thresh = float(meta.get("free_thresh", 0.1))

    def occupancy(self, x: float, y: float) -> float | None:
        """Return occupancy probability in [0,1], or None when outside the map."""
        col = int(math.floor((x - self.origin_x) / self.resolution))
        # map_server: row 0 is the top of the image = highest y
        row = self.height - 1 - int(math.floor((y - self.origin_y) / self.resolution))
        if not (0 <= col < self.width and 0 <= row < self.height):
            return None
        value = self.pixels[row * self.width + col]
        # map_server semantics: with negate=0 a white pixel (255) is free and a
        # black pixel (0) is fully occupied.
        occ = (255.0 - value) / 255.0
        if self.negate:
            occ = 1.0 - occ
        return occ

    def is_occupied(self, x: float, y: float) -> bool:
        occ = self.occupancy(x, y)
        return occ is None or occ > (1.0 - self.occupied_thresh)

    def clearance(self, x: float, y: float, max_radius: float = 3.0) -> float:
        """Largest r such that every sampled point within r of (x, y) is free."""
        step = self.resolution
        radius = step
        while radius <= max_radius:
            samples = max(8, int(2 * math.pi * radius / step))
            for k in range(samples):
                angle = 2 * math.pi * k / samples
                if self.is_occupied(x + radius * math.cos(angle), y + radius * math.sin(angle)):
                    return radius - step
            radius += step
        return max_radius


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("map_yaml")
    parser.add_argument(
        "--pose",
        action="append",
        default=[],
        help="map-frame 'x,y[,yaw]' candidate pose; repeatable",
    )
    parser.add_argument("--grid", action="store_true", help="print a coarse clearance grid")
    args = parser.parse_args()

    yaml_path = Path(args.map_yaml).expanduser().resolve()
    pgm = yaml_path.with_suffix(".pgm")
    occ = Occupancy(pgm, yaml_path)
    print(
        f"map {pgm.name}: {occ.width}x{occ.height} px, res={occ.resolution} m, "
        f"origin=({occ.origin_x}, {occ.origin_y}), "
        f"extent=({occ.width * occ.resolution:.2f} x {occ.height * occ.resolution:.2f}) m"
    )

    poses = []
    for item in args.pose:
        parts = [float(v) for v in item.replace(",", " ").split()]
        poses.append((parts[0], parts[1], parts[2] if len(parts) > 2 else 0.0))
    if not poses:
        poses = [(-3.0, 1.5, 0.0)]

    for x, y, yaw in poses:
        c = occ.clearance(x, y)
        print(
            f"pose map=({x:+.2f},{y:+.2f},{yaw:+.2f}) occupied={occ.is_occupied(x, y)} "
            f"clearance≈{c:.3f} m ({2 * c:.3f} m diameter)"
        )

    if args.grid:
        print("\nclearance grid (rows = y from high to low, cols = x low to high)")
        ys = [occ.origin_y + (occ.height - 1 - r) * occ.resolution for r in range(0, occ.height, 10)]
        xs = [occ.origin_x + c * occ.resolution for c in range(0, occ.width, 10)]
        header = "      " + "".join(f"{x:6.1f}" for x in xs)
        print(header)
        for y in reversed(ys):
            cells = "".join(f"{occ.clearance(x, y, 1.0):6.2f}" for x in xs)
            print(f"{y:6.1f}{cells}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
