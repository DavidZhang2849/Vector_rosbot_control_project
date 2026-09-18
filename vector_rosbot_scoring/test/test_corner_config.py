from pathlib import Path

import pytest

from vector_rosbot_scoring.corner_publisher import REQUIRED_CORNERS, load_corner_file


CONFIG = Path(__file__).parents[1] / "config" / "living_room_corners.yaml"


def test_checked_in_corner_calibration_is_exact_and_finite():
    frame_id, corners = load_corner_file(CONFIG)

    assert frame_id == "map"
    assert tuple(corners) == REQUIRED_CORNERS
    assert corners == {
        "C_0": (-3.88, 2.31),
        "C_1": (-3.88, -1.94),
        "C_2": (1.97, -1.94),
        "C_3": (1.97, 1.65),
    }


def test_corner_loader_rejects_missing_corner(tmp_path):
    path = tmp_path / "corners.yaml"
    path.write_text(
        "frame_id: map\ncorners:\n  C_0: {x: 0, y: 0}\n",
        encoding="utf-8",
    )

    with pytest.raises(ValueError, match="exactly C_0"):
        load_corner_file(path)
