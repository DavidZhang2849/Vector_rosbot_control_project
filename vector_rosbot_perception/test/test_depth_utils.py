import numpy as np

from vector_rosbot_perception.depth_utils import (
    backproject_pixel,
    center_roi,
    depth_to_meters,
    intrinsics_from_camera_info,
    median_depth_for_bbox,
    surface_clearance_for_bbox,
)


def test_16uc1_converts_millimetres_to_metres():
    assert np.allclose(depth_to_meters(np.array([[1000]], dtype=np.uint16), "16UC1"), [[1.0]])


def test_32fc1_is_already_in_metres():
    assert np.allclose(depth_to_meters(np.array([[1.25]], dtype=np.float32), "32FC1"), [[1.25]])


def test_median_filters_zero_nan_inf_and_out_of_range():
    depth = np.array([[0.0, np.nan], [np.inf, 2.0]], dtype=np.float32)
    assert median_depth_for_bbox(depth, "32FC1", (0, 0, 2, 2), 0.28, 5.0, 1.0) == 2.0


def test_depth_median_uses_all_valid_center_pixels():
    depth = np.array([[1000, 2000], [3000, 4000]], dtype=np.uint16)
    assert median_depth_for_bbox(depth, "16UC1", (0, 0, 2, 2), 0.1, 5.0, 1.0) == 2.5


def test_out_of_bounds_box_is_clipped():
    depth = np.ones((4, 4), dtype=np.float32)
    result = center_roi(depth, (-10, -2, 2, 2), 1.0)
    assert result is not None
    assert result[0].shape == (2, 2)


def test_no_valid_depth_returns_none():
    depth = np.zeros((3, 3), dtype=np.uint16)
    assert median_depth_for_bbox(depth, "16UC1", (0, 0, 3, 3), 0.28, 5.0) is None


def test_backproject_center_pixel():
    assert backproject_pixel(320, 240, 2.0, 400, 400, 320, 240) == (0.0, 0.0, 2.0)


def test_backproject_off_center_pixel_and_camera_info_fallback():
    assert backproject_pixel(420, 340, 2.0, 400, 500, 320, 240) == (0.5, 0.4, 2.0)
    assert intrinsics_from_camera_info([0.0] * 9, [400, 0, 320, 0, 0, 500, 240, 0, 0, 0, 1, 0]) == (400.0, 500.0, 320.0, 240.0)


def test_depth_outside_configured_range_returns_none():
    too_near = np.full((4, 4), 0.20, dtype=np.float32)
    too_far = np.full((4, 4), 1.60, dtype=np.float32)
    bbox = (0, 0, 4, 4)

    assert median_depth_for_bbox(too_near, "32FC1", bbox, 0.28, 1.50, 1.0) is None
    assert median_depth_for_bbox(too_far, "32FC1", bbox, 0.28, 1.50, 1.0) is None


def test_surface_clearance_is_near_zero_for_flat_surface():
    depth = np.ones((20, 20), dtype=np.float32)
    clearance = surface_clearance_for_bbox(
        depth, "32FC1", (6, 6, 14, 14), 1.0, 0.1, 5.0, 1.5, 10
    )
    assert clearance == 0.0


def test_surface_clearance_detects_object_above_local_table():
    depth = np.ones((20, 20), dtype=np.float32)
    depth[6:14, 6:14] = 0.90
    clearance = surface_clearance_for_bbox(
        depth, "32FC1", (6, 6, 14, 14), 0.90, 0.1, 5.0, 1.5, 10
    )
    assert np.isclose(clearance, 0.10)


def test_surface_clearance_adapts_to_different_table_heights():
    near_table = np.full((20, 20), 0.80, dtype=np.float32)
    far_table = np.full((20, 20), 1.40, dtype=np.float32)
    assert np.isclose(
        surface_clearance_for_bbox(
            near_table, "32FC1", (6, 6, 14, 14), 0.75, 0.1, 5.0, 1.5, 10
        ),
        0.05,
    )
    assert np.isclose(
        surface_clearance_for_bbox(
            far_table, "32FC1", (6, 6, 14, 14), 1.35, 0.1, 5.0, 1.5, 10
        ),
        0.05,
    )


def test_surface_clearance_fails_open_without_support_pixels():
    depth = np.zeros((10, 10), dtype=np.uint16)
    assert (
        surface_clearance_for_bbox(
            depth, "16UC1", (2, 2, 8, 8), 1.0, 0.1, 5.0, 1.5, 10
        )
        is None
    )
