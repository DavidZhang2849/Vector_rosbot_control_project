from pathlib import Path

import pytest

from vector_rosbot_navigation.sequential_waypoint_navigator import (
    DEFAULT_ROUTE,
    load_verified_route,
)


REGIONS_FILE = (
    Path(__file__).parents[2]
    / "vector_rosbot_mapping"
    / "config"
    / "regions.yaml"
)


def test_configured_route_has_five_verified_waypoints():
    frame_id, regions = load_verified_route(REGIONS_FILE, DEFAULT_ROUTE)

    assert frame_id == "map"
    assert list(regions) == DEFAULT_ROUTE
    assert len(regions) == 5


def test_unverified_waypoint_is_rejected(tmp_path):
    regions_file = tmp_path / "regions.yaml"
    regions_file.write_text(
        """frame_id: map
regions:
  disabled:
    position: [0.0, 0.0, 0.0]
    orientation: [0.0, 0.0, 0.0, 1.0]
    verified: false
""",
        encoding="utf-8",
    )

    with pytest.raises(ValueError, match="not enabled"):
        load_verified_route(regions_file, ["disabled"])
