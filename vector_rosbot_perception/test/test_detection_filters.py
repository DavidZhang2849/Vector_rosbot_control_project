import pytest

from vector_rosbot_perception.detection_filters import (
    bbox_geometry_rejection_reason,
    bbox_size_ratios,
    height_rejection_reason,
)


def test_bbox_size_ratios_are_resolution_independent():
    assert bbox_size_ratios((100, 100, 300, 300), 1000, 500) == pytest.approx((
        0.08,
        0.20,
        0.40,
    ))


def test_small_object_box_is_accepted():
    assert (
        bbox_geometry_rejection_reason(
            (500, 250, 580, 350), 1280, 720, 0.08, 0.45, 0.65
        )
        is None
    )


def test_large_table_edge_box_is_rejected_by_area():
    reason = bbox_geometry_rejection_reason(
        (470, 475, 1115, 720), 1280, 720, 0.08, 0.45, 0.65
    )
    assert reason is not None
    assert reason.startswith("area=")


def test_wide_shallow_box_is_rejected_by_width():
    reason = bbox_geometry_rejection_reason(
        (100, 300, 800, 350), 1000, 500, 0.20, 0.45, 0.90
    )
    assert reason is not None
    assert reason.startswith("width=")


def test_nonpositive_limit_disables_that_guard():
    assert (
        bbox_geometry_rejection_reason(
            (0, 0, 900, 490), 1000, 500, 0.0, 0.0, 0.0
        )
        is None
    )


def test_invalid_bbox_is_rejected_by_utility_contract():
    with pytest.raises(ValueError):
        bbox_size_ratios((5, 5, 5, 10), 100, 100)


def test_tabletop_object_height_is_accepted():
    assert height_rejection_reason(0.82, 0.70, 1.30) is None


def test_tall_bottle_map_height_is_accepted_by_relaxed_window():
    assert height_rejection_reason(1.40, 0.70, 1.50) is None


def test_below_table_detection_is_rejected_by_height():
    reason = height_rejection_reason(0.41, 0.70, 1.30)
    assert reason is not None
    assert reason.startswith("height=")


def test_height_above_the_window_is_rejected():
    reason = height_rejection_reason(1.62, 0.70, 1.50)
    assert reason is not None
    assert reason.startswith("height=")


def test_nonfinite_height_is_rejected():
    assert height_rejection_reason(float("nan"), 0.70, 1.30) == "height is not finite"


def test_nonpositive_height_bound_disables_that_side():
    assert height_rejection_reason(0.01, 0.0, 1.30) is None
    assert height_rejection_reason(9.90, 0.70, 0.0) is None
