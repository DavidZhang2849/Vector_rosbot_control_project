#!/usr/bin/env python3
"""Check (and, if asked, nudge) map regions against the costmap inflation layer.

The eight inspection waypoints live in ``vector_rosbot_mapping/config/regions.yaml``.
A waypoint that sits inside the inflation layer Nav2 builds from the saved
occupancy map has no valid goal cell nearby, so NavFn can intermittently fail to
plan and the sequential waypoint run stalls on that goal.  This tool re-checks
every named region against the *same* integer-cell inflation rule that
``nav2_costmap_2d::InflationLayer`` uses.  By default it only reports; with
``--write`` it moves the offending regions to the nearest point that is fully
outside the layer, with one guard cell around it, copying the orientation
quaternion verbatim so a scanner keeps facing the same direction as before.

The inflation radius is read from ``nav2_params.yaml`` (the largest radius across
the local and global costmaps) so this check follows the live configuration, and
``--inflation-radius`` overrides it for what-if analysis.

Inflation model (nav2_costmap_2d/plugins/inflation_layer.cpp, Humble):

* ``cell_inflation_radius = ceil(inflation_radius / resolution)``
  (0.55 m at 0.05 m/cell -> 11 cells)
* a cell is inflated when ``hypot(dx, dy) <= cell_inflation_radius`` for the
  integer cell offset ``(dx, dy)`` to the nearest lethal cell
* the optional guard band rejects a target whose whole 3x3 block is not free and
  uninflated, i.e. the target cell and its 8 neighbours must all have cost 0, so
  localisation or rasterisation error cannot push the pose back onto the
  inflation boundary

The script is intentionally dependency free (no numpy/PIL) and reads the PGM
directly with the ``map_server`` semantics already used by
``scripts/tuning/map_clearance.py``.  It edits only the ``position:`` line of
the affected regions so the comments and the rest of the file are preserved.
"""

from __future__ import annotations

import argparse
import math
import re
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import yaml

PROJECT_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MAP_YAML = (
    PROJECT_ROOT / "vector_rosbot_mapping" / "maps" / "example_map.yaml"
)
DEFAULT_REGIONS = (
    PROJECT_ROOT / "vector_rosbot_mapping" / "config" / "regions.yaml"
)
NAVIGATION_CONFIG = (
    PROJECT_ROOT / "vector_rosbot_navigation" / "config" / "navigation.yaml"
)
NAV2_PARAMS = (
    PROJECT_ROOT / "vector_rosbot_navigation" / "config" / "nav2_params.yaml"
)
INFLATION_FALLBACK = 0.55

ROUTE_FALLBACK = [
    "living_room_scantable_1.1",
    "living_room_scantable_2.1",
    "living_room_scantable_2.2",
    "living_room_scantable_3.1",
    "living_room_scantable_3.2",
    "living_room_scantable_4.1",
    "living_room_scantable_4.2",
    "dining_table_approach",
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
    index += 1  # single whitespace separating maxval from the payload
    pixels = data[index : index + width * height]
    if len(pixels) != width * height:
        raise ValueError("truncated PGM payload")
    return width, height, pixels


def read_map_yaml(path: Path) -> Dict[str, float]:
    return yaml.safe_load(path.read_text(encoding="utf-8")) or {}


def read_inflation_radius(params_path: Path) -> float:
    """Largest inflation radius across the configured Nav2 costmaps."""
    data = yaml.safe_load(params_path.read_text(encoding="utf-8")) or {}
    radii = []
    for costmap in ("local_costmap", "global_costmap"):
        block = data.get(costmap, {}).get(costmap, {}).get("ros__parameters", {})
        radius = block.get("inflation_layer", {}).get("inflation_radius")
        if radius is not None:
            radii.append(float(radius))
    return max(radii) if radii else INFLATION_FALLBACK


class OccupancyGrid:
    """Occupied / free / unknown cells plus the Nav2 inflation mask."""

    def __init__(self, map_yaml: Path, inflation_radius: float) -> None:
        meta = read_map_yaml(map_yaml)
        self.resolution = float(meta["resolution"])
        origin = meta.get("origin", [0.0, 0.0, 0.0])
        self.origin_x = float(origin[0])
        self.origin_y = float(origin[1])
        self.negate = int(meta.get("negate", 0))
        self.occupied_thresh = float(meta.get("occupied_thresh", 0.9))
        self.free_thresh = float(meta.get("free_thresh", 0.1))
        self.width, self.height, self.pixels = read_pgm(
            map_yaml.with_suffix(".pgm")
        )

        self.free = [False] * (self.width * self.height)
        self.occupied = [False] * (self.width * self.height)
        for index, value in enumerate(self.pixels):
            probability = (255.0 - value) / 255.0
            if self.negate:
                probability = 1.0 - probability
            self.occupied[index] = probability > self.occupied_thresh
            self.free[index] = probability < self.free_thresh

        self.inflation_radius = inflation_radius
        # Costmap2D::cellDistance(): ceil(radius / resolution).
        # 0.55 m at 0.05 m/cell -> 11 cells.
        self.cell_inflation_radius = int(
            math.ceil(inflation_radius / self.resolution)
        )
        self.inflated = self._build_inflated()
        self.clear = [
            self.free[index] and not self.inflated[index]
            for index in range(len(self.free))
        ]
        self.safe = self._build_safe()

    # -- grid helpers -----------------------------------------------------
    def index(self, col: int, row: int) -> int:
        return row * self.width + col

    def in_bounds(self, col: int, row: int) -> bool:
        return 0 <= col < self.width and 0 <= row < self.height

    def world_to_cell(self, x: float, y: float) -> Tuple[int, int]:
        col = int(math.floor((x - self.origin_x) / self.resolution))
        row = self.height - 1 - int(
            math.floor((y - self.origin_y) / self.resolution)
        )
        return col, row

    def cell_to_world(self, col: int, row: int) -> Tuple[float, float]:
        x = self.origin_x + (col + 0.5) * self.resolution
        y = self.origin_y + (self.height - 1 - row + 0.5) * self.resolution
        return x, y

    # -- masks ------------------------------------------------------------
    def _build_inflated(self) -> List[bool]:
        """Replicate InflationLayer::enqueue's integer-offset radius test."""
        radius = self.cell_inflation_radius
        offsets = [
            (dx, dy)
            for dx in range(-radius, radius + 1)
            for dy in range(-radius, radius + 1)
            if dx * dx + dy * dy <= radius * radius
        ]
        source_cols = [
            index % self.width
            for index, occupied in enumerate(self.occupied)
            if occupied
        ]
        source_rows = [
            index // self.width
            for index, occupied in enumerate(self.occupied)
            if occupied
        ]
        inflated = [False] * (self.width * self.height)
        for col, row in zip(source_cols, source_rows):
            for dx, dy in offsets:
                ncol, nrow = col + dx, row + dy
                if self.in_bounds(ncol, nrow):
                    inflated[self.index(ncol, nrow)] = True
        return inflated

    def _build_safe(self) -> List[bool]:
        """A cell is safe when its whole 3x3 block is free and uninflated."""
        safe = [False] * (self.width * self.height)
        for row in range(1, self.height - 1):
            for col in range(1, self.width - 1):
                if not self.clear[self.index(col, row)]:
                    continue
                block_clear = True
                for drow in (-1, 0, 1):
                    for dcol in (-1, 0, 1):
                        if not self.clear[self.index(col + dcol, row + drow)]:
                            block_clear = False
                            break
                    if not block_clear:
                        break
                safe[self.index(col, row)] = block_clear
        return safe

    # -- queries ----------------------------------------------------------
    def clearance_cells(self, col: int, row: int, limit: int) -> float:
        """Integer-offset hypot distance to the nearest lethal cell.

        This is the quantity ``InflationLayer`` compares against
        ``cell_inflation_radius``, so it can be printed directly against that
        threshold.  Returns ``inf`` when no lethal cell is inside ``limit``.
        """
        if not self.in_bounds(col, row):
            return -1.0
        best = math.inf
        for dx in range(-limit, limit + 1):
            for dy in range(-limit, limit + 1):
                ncol, nrow = col + dx, row + dy
                if self.in_bounds(ncol, nrow) and self.occupied[
                    self.index(ncol, nrow)
                ]:
                    best = min(best, math.hypot(dx, dy))
        return best

    def line_of_sight(self, start: Tuple[int, int], end: Tuple[int, int]) -> bool:
        """Bresenham line; every cell after the start must be known free space.

        Only walls and unmapped cells block a micro-move.  The inflation band
        itself is a soft cost region that the move is deliberately leaving, so
        it must not block the straight line to the new pose.
        """
        col, row = start
        end_col, end_row = end
        dcol = abs(end_col - col)
        drow = abs(end_row - row)
        step_col = 1 if end_col >= col else -1
        step_row = 1 if end_row >= row else -1
        error = dcol - drow
        first = True
        while True:
            if not first:
                if not self.in_bounds(col, row) or not self.free[
                    self.index(col, row)
                ]:
                    return False
            if (col, row) == (end_col, end_row):
                return True
            first = False
            doubled = 2 * error
            if doubled > -drow:
                error -= drow
                col += step_col
            if doubled < dcol:
                error += dcol
                row += step_row


def load_route(path: Path) -> List[str]:
    """Read the configured eight-waypoint route, falling back to the default."""
    try:
        config = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        route = config["sequential_waypoint_navigator"]["ros__parameters"][
            "route"
        ]
        if isinstance(route, list) and route:
            return [str(name) for name in route]
    except (OSError, KeyError, TypeError, yaml.YAMLError):
        pass
    return list(ROUTE_FALLBACK)


def nearest_safe_cell(
    grid: OccupancyGrid,
    origin_x: float,
    origin_y: float,
    col: int,
    row: int,
    max_search_cells: int,
) -> Optional[Tuple[int, int]]:
    """Closest safe cell to the original pose, reachable without crossing a wall."""
    best: Optional[Tuple[int, int]] = None
    best_distance = math.inf
    for dx in range(-max_search_cells, max_search_cells + 1):
        for dy in range(-max_search_cells, max_search_cells + 1):
            if dx == 0 and dy == 0:
                continue
            if dx * dx + dy * dy > max_search_cells * max_search_cells:
                continue
            ncol, nrow = col + dx, row + dy
            if not grid.in_bounds(ncol, nrow):
                continue
            if not grid.safe[grid.index(ncol, nrow)]:
                continue
            if not grid.line_of_sight((col, row), (ncol, nrow)):
                continue
            nx, ny = grid.cell_to_world(ncol, nrow)
            distance = math.hypot(nx - origin_x, ny - origin_y)
            if distance < best_distance:
                best_distance = distance
                best = (ncol, nrow)
    return best


def format_position(position: Sequence[float]) -> str:
    return f"[{position[0]!r}, {position[1]!r}, {position[2]!r}]"


def replace_position_line(text: str, name: str, position: Sequence[float]) -> str:
    """Replace only the position: line inside one top-level region block."""
    pattern = re.compile(
        r"(^  " + re.escape(name) + r":\n(?:    .*\n)*?    position: )"
        r"\[[^\]]*\]",
        re.MULTILINE,
    )
    replacement = (
        r"\g<1>"
        f"[{position[0]:.6f}, {position[1]:.6f}, {position[2]:.6f}]"
    )
    updated, count = pattern.subn(replacement, text)
    if count != 1:
        raise ValueError(
            f"expected exactly one position line for '{name}', found {count}"
        )
    return updated


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", type=Path, default=DEFAULT_MAP_YAML)
    parser.add_argument("--regions", type=Path, default=DEFAULT_REGIONS)
    parser.add_argument(
        "--navigation-config",
        type=Path,
        default=NAVIGATION_CONFIG,
        help="file whose sequential_waypoint_navigator.route selects the names",
    )
    parser.add_argument(
        "--params-file",
        type=Path,
        default=NAV2_PARAMS,
        help="Nav2 params file to read inflation_radius from by default",
    )
    parser.add_argument(
        "--inflation-radius",
        type=float,
        default=None,
        help=(
            "costmap inflation radius in metres; defaults to the largest value "
            "in --params-file (currently 0.55)"
        ),
    )
    parser.add_argument(
        "--names",
        nargs="+",
        default=None,
        help="explicit region names to check (default: configured route)",
    )
    parser.add_argument(
        "--all-regions",
        action="store_true",
        help="check every region in the file instead of the route",
    )
    parser.add_argument(
        "--max-search",
        type=float,
        default=1.5,
        help="largest micro-move to consider, in metres (default: %(default)s)",
    )
    parser.add_argument(
        "--strict",
        action="store_true",
        help=(
            "also flag a region whose 3x3 guard band touches the inflation "
            "layer, not only a region whose own cell is inflated"
        ),
    )
    parser.add_argument(
        "--write",
        action="store_true",
        help="rewrite regions.yaml; without it this is a dry run",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    map_yaml = args.map.expanduser().resolve()
    regions_path = args.regions.expanduser().resolve()
    params_path = args.params_file.expanduser().resolve()
    if args.inflation_radius is None:
        inflation_radius = read_inflation_radius(params_path)
        radius_source = f"from {params_path.name}"
    else:
        inflation_radius = float(args.inflation_radius)
        radius_source = "from --inflation-radius"
    grid = OccupancyGrid(map_yaml, inflation_radius)
    max_search_cells = max(
        1, int(math.floor(args.max_search / grid.resolution))
    )

    text = regions_path.read_text(encoding="utf-8")
    data = yaml.safe_load(text) or {}
    regions = data.get("regions", {})
    if args.all_regions:
        names = list(regions)
    elif args.names:
        names = list(args.names)
    else:
        names = load_route(args.navigation_config.expanduser())

    print(
        f"map={map_yaml.name} {grid.width}x{grid.height}px "
        f"res={grid.resolution} origin=({grid.origin_x}, {grid.origin_y})"
    )
    print(
        f"inflation_radius={inflation_radius:.2f} m {radius_source} -> "
        f"cell_inflation_radius={grid.cell_inflation_radius} cells"
    )
    print()

    changes: List[Tuple[str, List[float], List[float], float, float, float]] = []
    failures: List[str] = []
    inside_total = 0
    for name in names:
        region = regions.get(name)
        if not isinstance(region, dict):
            failures.append(f"{name}: unknown region")
            continue
        position = [float(value) for value in region["position"]]
        col, row = grid.world_to_cell(position[0], position[1])
        if not grid.in_bounds(col, row):
            failures.append(f"{name}: pose is outside the map")
            continue
        cell_index = grid.index(col, row)
        start_clearance = grid.clearance_cells(
            col, row, grid.cell_inflation_radius + 2
        )
        inside = grid.inflated[cell_index]
        safe = grid.safe[cell_index]
        clearance_text = (
            f"{start_clearance:5.2f}" if math.isfinite(start_clearance) else "  inf"
        )
        status = "INSIDE inflation" if inside else "outside inflation"
        if not safe and not inside:
            status += " (guard band touched)"
        print(
            f"{name:30s} ({position[0]:+.3f}, {position[1]:+.3f}) "
            f"cells={clearance_text} / {grid.cell_inflation_radius}  {status}"
        )
        needs_move = inside or (args.strict and not safe)
        if not needs_move:
            continue
        inside_total += 1
        target = nearest_safe_cell(
            grid, position[0], position[1], col, row, max_search_cells
        )
        if target is None:
            failures.append(
                f"{name}: no safe cell within {args.max_search:.2f} m"
            )
            continue
        new_x, new_y = grid.cell_to_world(*target)
        new_position = [new_x, new_y, position[2]]
        distance = math.hypot(new_x - position[0], new_y - position[1])
        direction = math.degrees(
            math.atan2(new_y - position[1], new_x - position[0])
        )
        end_clearance = grid.clearance_cells(
            target[0], target[1], grid.cell_inflation_radius + 2
        )
        changes.append(
            (
                name,
                position,
                new_position,
                distance,
                start_clearance,
                end_clearance,
            )
        )
        print(
            f"    -> move to ({new_x:+.3f}, {new_y:+.3f}) "
            f"by {distance * 100:.1f} cm at {direction:+.0f} deg; "
            f"cells {start_clearance:.2f} -> {end_clearance:.2f}"
        )

    print()
    criterion = (
        "outside the inflation layer and its 3x3 guard band"
        if args.strict
        else "outside the inflation layer"
    )
    if not failures and not changes:
        print(
            f"OK: all {len(names)} checked region(s) are {criterion} "
            f"({inflation_radius:.2f} m)."
        )
        return 0
    for failure in failures:
        print(f"FAIL: {failure}")
    print(
        f"{inside_total} of {len(names)} checked region(s) are not {criterion} "
        f"({inflation_radius:.2f} m)."
    )

    updated = text
    for name, _old, new_position, *_rest in changes:
        updated = replace_position_line(updated, name, new_position)
    if args.write and changes:
        regions_path.write_text(updated, encoding="utf-8")
        print(f"wrote {regions_path}")
    elif changes:
        print("dry run: pass --write to apply these positions")
        for name, old, new, distance, *_rest in changes:
            print(
                f"  {name}: {format_position(old)} -> "
                f"{format_position(new)}"
            )
    # A dry run that found problems, or a region with no safe target, is a
    # failure signal for a clearance check.
    return 1 if (failures or not args.write) else 0


if __name__ == "__main__":
    raise SystemExit(main())
