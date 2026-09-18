from pathlib import Path

import pytest
import yaml

from vector_rosbot_navigation.sequential_waypoint_navigator import (
    DEFAULT_ROUTE,
    load_verified_route,
    nonnegative_wait_seconds,
)


REGIONS_FILE = (
    Path(__file__).parents[2]
    / "vector_rosbot_mapping"
    / "config"
    / "regions.yaml"
)
NAVIGATION_CONFIG = Path(__file__).parents[1] / "config" / "navigation.yaml"
NAV2_CONFIG = Path(__file__).parents[1] / "config" / "nav2_params.yaml"


def test_configured_route_has_eight_verified_waypoints():
    frame_id, regions = load_verified_route(REGIONS_FILE, DEFAULT_ROUTE)

    assert frame_id == "map"
    assert list(regions) == DEFAULT_ROUTE
    assert len(regions) == 8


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


def test_two_second_dwell_is_not_clamped_to_old_five_second_minimum():
    config = yaml.safe_load(NAVIGATION_CONFIG.read_text(encoding="utf-8"))
    wait_seconds = config["sequential_waypoint_navigator"]["ros__parameters"][
        "wait_seconds"
    ]

    assert wait_seconds == 2.0
    assert nonnegative_wait_seconds(wait_seconds) == 2.0


def test_rotation_shim_turns_to_paths_that_start_behind_robot():
    config = yaml.safe_load(NAV2_CONFIG.read_text(encoding="utf-8"))
    controller = config["controller_server"]["ros__parameters"]["FollowPath"]

    assert controller["plugin"] == (
        "nav2_rotation_shim_controller::RotationShimController"
    )
    assert controller["primary_controller"] == "dwb_core::DWBLocalPlanner"
    assert controller["angular_disengage_threshold"] < controller[
        "angular_dist_threshold"
    ]
    assert controller["rotate_to_heading_angular_vel"] <= controller[
        "max_vel_theta"
    ]
