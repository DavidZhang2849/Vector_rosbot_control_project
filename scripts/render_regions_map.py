#!/usr/bin/env python3
"""Render the regions.yaml inspection waypoints on the saved occupancy map.

Produces ``vector_rosbot_mapping/maps/regions_waypoints.png``: the
``example_map.pgm`` background, a numbered marker plus a heading arrow for every
navigable region in file order, and a side list with each name, map position and
yaw.  ``start`` (``navigate: false``) is drawn as a plain marker because it is a
start marker, not part of the inspection route.

The waypoint set and order come from ``regions.yaml`` itself - the same source
``sequential_waypoint_navigator`` uses - so the figure never drifts from the
route.  Re-run it after editing regions.yaml:

    python3 src/vector_rosbot_control_project/scripts/render_regions_map.py
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
from typing import Dict, List, Sequence, Tuple

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402  (backend must be set first)
import numpy as np  # noqa: E402
import yaml  # noqa: E402

PROJECT_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MAP = PROJECT_ROOT / "vector_rosbot_mapping" / "maps" / "example_map.yaml"
DEFAULT_REGIONS = (
    PROJECT_ROOT / "vector_rosbot_mapping" / "config" / "regions.yaml"
)
DEFAULT_OUTPUT = (
    PROJECT_ROOT / "vector_rosbot_mapping" / "maps" / "regions_waypoints.png"
)

CJK_FONTS = [
    "Noto Sans CJK JP",
    "Noto Sans CJK SC",
    "Droid Sans Fallback",
    "WenQuanYi Zen Hei",
    "DejaVu Sans",
]

WAYPOINT_COLORS = [
    "#d62728",
    "#ff7f0e",
    "#2ca02c",
    "#17becf",
    "#1f77b4",
    "#9467bd",
    "#8c564b",
    "#e377c2",
    "#7f7f7f",
    "#bcbd22",
]


def read_pgm(path: Path) -> Tuple[int, int, bytes]:
    """Read an 8-bit binary (P5) PGM, skipping comments, as map_server does."""
    data = path.read_bytes()
    fields: List[bytes] = []
    index = 0
    while len(fields) < 4 and index < len(data):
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
    magic, width, height, maxval = (
        fields[0],
        int(fields[1]),
        int(fields[2]),
        int(fields[3]),
    )
    if magic != b"P5":
        raise ValueError(f"only binary PGM (P5) supported, got {magic!r}")
    if maxval > 255:
        raise ValueError("only 8-bit PGM supported")
    index += 1
    pixels = data[index : index + width * height]
    if len(pixels) != width * height:
        raise ValueError("truncated PGM payload")
    return width, height, pixels


def load_map(map_yaml: Path) -> Tuple[np.ndarray, float, float, float]:
    """Return an RGB background image with its resolution and origin."""
    meta = yaml.safe_load(map_yaml.read_text(encoding="utf-8")) or {}
    resolution = float(meta["resolution"])
    origin = meta.get("origin", [0.0, 0.0, 0.0])
    origin_x, origin_y = float(origin[0]), float(origin[1])
    negate = int(meta.get("negate", 0))
    occupied_thresh = float(meta.get("occupied_thresh", 0.9))
    free_thresh = float(meta.get("free_thresh", 0.1))

    width, height, pixels = read_pgm(map_yaml.with_suffix(".pgm"))
    image = np.frombuffer(pixels, dtype=np.uint8).reshape(height, width).astype(float)
    probability = (255.0 - image) / 255.0
    if negate:
        probability = 1.0 - probability
    occupied = probability > occupied_thresh
    free = probability < free_thresh
    unknown = ~occupied & ~free

    rgb = np.full((height, width, 3), 255, dtype=np.uint8)
    rgb[unknown] = (205, 205, 205)
    rgb[occupied] = (25, 25, 25)
    return rgb, resolution, origin_x, origin_y


def yaw_from_quaternion(orientation: Sequence[float]) -> float:
    x, y, z, w = (float(value) for value in orientation)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def navigable_names(regions: Dict[str, dict]) -> List[str]:
    return [
        name
        for name, region in regions.items()
        if isinstance(region, dict)
        and bool(region.get("verified", False))
        and bool(region.get("navigate", True))
    ]


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", type=Path, default=DEFAULT_MAP)
    parser.add_argument("--regions", type=Path, default=DEFAULT_REGIONS)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--dpi", type=int, default=160)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    map_yaml = args.map.expanduser().resolve()
    regions_path = args.regions.expanduser().resolve()
    output = args.output.expanduser().resolve()

    plt.rcParams["font.sans-serif"] = CJK_FONTS
    plt.rcParams["axes.unicode_minus"] = False

    rgb, resolution, origin_x, origin_y = load_map(map_yaml)
    height, width = rgb.shape[:2]
    data = yaml.safe_load(regions_path.read_text(encoding="utf-8")) or {}
    regions = data.get("regions", {})
    frame_id = str(data.get("frame_id", "map"))
    names = navigable_names(regions)
    if not names:
        raise SystemExit("regions.yaml lists no navigable region")

    figure = plt.figure(figsize=(15.5, 9.2))
    grid = figure.add_gridspec(1, 2, width_ratios=[2.25, 1.0], wspace=0.05)
    ax = figure.add_subplot(grid[0, 0])
    legend_ax = figure.add_subplot(grid[0, 1])
    legend_ax.axis("off")

    ax.imshow(
        rgb,
        extent=[
            origin_x,
            origin_x + width * resolution,
            origin_y,
            origin_y + height * resolution,
        ],
        origin="upper",
        interpolation="nearest",
        zorder=1,
    )

    # start is in regions.yaml but navigate: false, so show it without a number.
    start_region = regions.get("start")
    if isinstance(start_region, dict) and not start_region.get("navigate", True):
        sx, sy = (float(v) for v in start_region["position"][:2])
        ax.scatter(
            [sx],
            [sy],
            s=110,
            marker="X",
            c="#555555",
            edgecolors="white",
            linewidths=1.2,
            zorder=4,
        )
        ax.annotate(
            "start（navigate: false）",
            (sx, sy),
            textcoords="offset points",
            xytext=(8, 8),
            fontsize=8,
            color="#333333",
        )

    arrow_length = 0.42
    for index, name in enumerate(names):
        region = regions[name]
        x, y = (float(v) for v in region["position"][:2])
        color = WAYPOINT_COLORS[index % len(WAYPOINT_COLORS)]
        headings = [region["orientation"]] + list(
            region.get("extra_orientations", [])
        )

        for heading_index, orientation in enumerate(headings):
            yaw = yaw_from_quaternion(orientation)
            dx = arrow_length * math.cos(yaw)
            dy = arrow_length * math.sin(yaw)
            ax.annotate(
                "",
                xy=(x + dx, y + dy),
                xytext=(x, y),
                arrowprops=dict(
                    arrowstyle="-|>",
                    color=color,
                    linewidth=2.2 if heading_index == 0 else 1.5,
                    linestyle="solid" if heading_index == 0 else "dashed",
                    mutation_scale=16,
                    alpha=1.0 if heading_index == 0 else 0.8,
                ),
                zorder=6,
            )
        ax.scatter(
            [x],
            [y],
            s=320,
            c=color,
            edgecolors="white",
            linewidths=1.6,
            zorder=7,
        )
        ax.text(
            x,
            y,
            str(index + 1),
            color="white",
            ha="center",
            va="center",
            fontsize=9,
            fontweight="bold",
            zorder=8,
        )

    ax.set_aspect("equal")
    ax.set_xlim(origin_x, origin_x + width * resolution)
    ax.set_ylim(origin_y, origin_y + height * resolution)
    ax.set_xlabel(f"x / m（{frame_id}）")
    ax.set_ylabel(f"y / m（{frame_id}）")
    ax.set_title(
        f"全部巡检航点：位置与最终朝向（共 {len(names)} 点，按 regions.yaml 顺序）",
        fontsize=13,
        pad=12,
    )
    ax.text(
        0.0,
        1.005,
        "底图 example_map.pgm；圆点=目标位置，箭头=到达后正前方（yaw）",
        transform=ax.transAxes,
        fontsize=9,
        color="#444444",
    )

    legend_ax.set_title("航点清单", fontsize=13, loc="left", pad=12)
    top = 0.94
    step = 0.09
    for index, name in enumerate(names):
        region = regions[name]
        x, y = (float(v) for v in region["position"][:2])
        yaw = math.degrees(yaw_from_quaternion(region["orientation"]))
        color = WAYPOINT_COLORS[index % len(WAYPOINT_COLORS)]
        row = top - index * step
        legend_ax.scatter(
            [0.03], [row], s=230, c=color, edgecolors="white", linewidths=1.4
        )
        legend_ax.text(
            0.03,
            row,
            str(index + 1),
            color="white",
            ha="center",
            va="center",
            fontsize=8,
            fontweight="bold",
        )
        legend_ax.text(
            0.11,
            row + 0.028,
            name,
            fontsize=10,
            fontweight="bold",
            va="center",
            color="#111111",
        )
        extra = region.get("extra_orientations", [])
        detail = f"位置 ({x:+.3f}, {y:+.3f}) m    朝向 yaw = {yaw:+.1f}°"
        if extra:
            detail += f"    另 {len(extra)} 个原地朝向"
        legend_ax.text(
            0.11,
            row - 0.022,
            detail,
            fontsize=9,
            va="center",
            color="#444444",
        )

    legend_ax.set_xlim(0.0, 1.0)
    legend_ax.set_ylim(0.0, 1.0)
    legend_ax.text(
        0.02,
        0.14,
        "实线箭头=到达朝向；虚线箭头=停留后原地转向的额外朝向",
        fontsize=9,
        color="#444444",
    )
    legend_ax.text(
        0.02,
        0.09,
        "× start：起点标记，navigate: false，不参与巡检",
        fontsize=9,
        color="#444444",
    )
    legend_ax.text(
        0.02,
        0.03,
        f"map 范围：x=[{origin_x:.2f}, {origin_x + width * resolution:.2f}] m，"
        f"y=[{origin_y:.2f}, {origin_y + height * resolution:.2f}] m",
        fontsize=9,
        color="#444444",
    )

    output.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output, dpi=args.dpi, bbox_inches="tight", facecolor="white")
    plt.close(figure)
    print(f"wrote {output} ({len(names)} waypoints)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
