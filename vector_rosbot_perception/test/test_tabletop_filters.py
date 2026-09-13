import numpy as np

from vector_rosbot_perception.tabletop_filters import (
    TabletopValidation,
    combined_support_rejection_reason,
    depth_bimodality_rejection_reason,
    support_ring_point_cloud,
    target_up_in_source_frame,
    validate_tabletop_candidate,
)


def test_negative_clearance_is_overridden_by_valid_table_plane_and_hull():
    accepted_plane = TabletopValidation(None, object_height=0.10)

    reason = combined_support_rejection_reason(
        -0.05, 0.02, table_plane_enabled=True, table_validation=accepted_plane
    )

    assert reason is None


def test_clearance_and_plane_must_both_fail_before_combined_rejection():
    rejected_plane = TabletopValidation("outside support hull margin=0.005m")

    reason = combined_support_rejection_reason(
        -0.05, 0.02, table_plane_enabled=True, table_validation=rejected_plane
    )

    assert reason is not None
    assert "surface clearance=-0.050m<0.020m" in reason
    assert "outside support hull" in reason


def test_negative_clearance_remains_final_when_plane_filter_is_disabled():
    reason = combined_support_rejection_reason(
        -0.05, 0.02, table_plane_enabled=False
    )

    assert reason == "surface clearance=-0.050m<0.020m"


def test_object_depth_inside_box_does_not_make_support_ring_bimodal():
    depth = np.ones((30, 30), dtype=np.float32)
    depth[10:20, 10:20] = 0.85

    reason = depth_bimodality_rejection_reason(
        depth, "32FC1", (10, 10, 20, 20), 0.2, 3.0, 2.0, 80, 0.10, 0.20
    )

    assert reason is None


def test_table_edge_creates_two_substantial_support_depth_clusters():
    depth = np.ones((30, 30), dtype=np.float32)
    depth[15:30, :] = 1.40

    reason = depth_bimodality_rejection_reason(
        depth, "32FC1", (10, 10, 20, 20), 0.2, 3.0, 2.0, 80, 0.10, 0.20
    )

    assert reason is not None
    assert reason.startswith("gap=0.400m")


def test_support_ring_point_cloud_excludes_detection_interior():
    depth = np.ones((20, 20), dtype=np.float32)
    depth[6:14, 6:14] = 0.80
    points = support_ring_point_cloud(
        depth,
        "32FC1",
        (6, 6, 14, 14),
        0.2,
        3.0,
        1.5,
        1,
        100.0,
        100.0,
        10.0,
        10.0,
    )

    assert points.shape[0] > 0
    assert np.allclose(points[:, 2], 1.0)


def test_depth_ring_and_plane_hull_accept_a_supported_object():
    depth = np.ones((40, 40), dtype=np.float32)
    depth[15:25, 15:25] = 0.90
    points = support_ring_point_cloud(
        depth,
        "32FC1",
        (15, 15, 25, 25),
        0.2,
        3.0,
        2.0,
        1,
        100.0,
        100.0,
        20.0,
        20.0,
    )

    result = validate_tabletop_candidate(
        points,
        candidate_point=(0.0, 0.0, 0.90),
        expected_up=(0.0, 0.0, -1.0),
        plane_distance_threshold=0.005,
        maximum_tilt_degrees=15.0,
        minimum_plane_inliers=80,
        minimum_plane_inlier_ratio=0.80,
        minimum_object_height=0.02,
        maximum_object_height=0.65,
        minimum_hull_area=0.005,
        hull_margin=0.005,
    )

    assert result.reason is None
    assert np.isclose(result.object_height, 0.10)


def _horizontal_support_grid():
    coordinates = np.linspace(-0.20, 0.20, 11)
    return np.array(
        [(x, y, 1.0) for x in coordinates for y in coordinates],
        dtype=np.float64,
    )


def _validate(points, candidate):
    return validate_tabletop_candidate(
        points,
        candidate,
        expected_up=(0.0, 0.0, -1.0),
        plane_distance_threshold=0.005,
        maximum_tilt_degrees=15.0,
        minimum_plane_inliers=50,
        minimum_plane_inlier_ratio=0.60,
        minimum_object_height=0.02,
        maximum_object_height=0.65,
        minimum_hull_area=0.01,
        hull_margin=0.01,
    )


def test_candidate_above_plane_and_inside_hull_is_accepted():
    result = _validate(_horizontal_support_grid(), (0.0, 0.0, 0.90))

    assert result.reason is None
    assert np.isclose(result.object_height, 0.10)
    assert result.plane_inlier_ratio == 1.0


def test_tall_bottle_above_plane_is_inside_relaxed_height_window():
    result = _validate(_horizontal_support_grid(), (0.0, 0.0, 0.45))

    assert result.reason is None
    assert np.isclose(result.object_height, 0.55)


def test_candidate_above_relaxed_height_window_is_still_rejected():
    result = _validate(_horizontal_support_grid(), (0.0, 0.0, 0.30))

    assert result.reason is not None
    assert result.reason.startswith("plane height=")


def test_candidate_behind_table_edge_is_outside_support_hull():
    result = _validate(_horizontal_support_grid(), (0.30, 0.0, 0.90))

    assert result.reason is not None
    assert result.reason.startswith("outside support hull")


def test_flat_false_candidate_is_rejected_by_plane_height():
    result = _validate(_horizontal_support_grid(), (0.0, 0.0, 0.995))

    assert result.reason is not None
    assert result.reason.startswith("plane height=")


def test_vertical_background_cannot_be_used_as_table_support():
    coordinates = np.linspace(-0.20, 0.20, 11)
    wall = np.array(
        [(0.0, y, z) for y in coordinates for z in np.linspace(0.8, 1.2, 11)],
        dtype=np.float64,
    )

    result = _validate(wall, (0.0, 0.0, 0.90))

    assert result.reason == "no horizontal support plane"


def test_target_up_is_rotated_back_to_camera_frame():
    assert np.allclose(target_up_in_source_frame((0.0, 0.0, 0.0, 1.0)), (0, 0, 1))
    # 180 degrees around X maps source +Z to target -Z, so target +Z is source -Z.
    assert np.allclose(target_up_in_source_frame((1.0, 0.0, 0.0, 0.0)), (0, 0, -1))
