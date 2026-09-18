import numpy as np
import pytest

from vector_rosbot_perception.tabletop_filters import (
    TabletopValidation,
    combined_support_rejection_reason,
    depth_bimodality_rejection_reason,
    distance_relaxed_minimum,
    nearest_support_plane_rejection_reason,
    occlusion_step_rejection_reason,
    penetration_rejection_reason,
    split_depth_clusters,
    support_ring_point_cloud,
    target_up_in_source_frame,
    validate_tabletop_candidate,
)


def test_distance_relaxation_preserves_near_gate_and_smoothly_relaxes_far_gate():
    assert distance_relaxed_minimum(1.00, 1.10, 1.50, 0.45, 0.30) == 0.45
    assert distance_relaxed_minimum(1.30, 1.10, 1.50, 0.45, 0.30) == pytest.approx(
        0.375
    )
    assert distance_relaxed_minimum(1.50, 1.10, 1.50, 0.45, 0.30) == 0.30
    assert distance_relaxed_minimum(1.80, 1.10, 1.50, 0.45, 0.30) == 0.30


def test_distance_relaxation_cannot_make_far_gate_stricter_than_near_gate():
    assert distance_relaxed_minimum(1.80, 1.10, 1.50, 0.30, 0.45) == 0.30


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


def test_relaxed_far_ratio_accepts_noisy_support_but_keeps_hull_guard():
    table = _horizontal_support_grid()
    rng = np.random.default_rng(12)
    vertical_clutter = np.column_stack(
        (
            np.full(180, 0.35),
            rng.uniform(-0.30, 0.30, 180),
            rng.uniform(1.20, 1.60, 180),
        )
    )
    points = np.vstack((table, vertical_clutter))
    arguments = dict(
        expected_up=(0.0, 0.0, -1.0),
        plane_distance_threshold=0.005,
        maximum_tilt_degrees=15.0,
        minimum_plane_inliers=50,
        minimum_object_height=0.02,
        maximum_object_height=0.65,
        minimum_hull_area=0.01,
        hull_margin=0.01,
        ransac_iterations=200,
    )

    strict = validate_tabletop_candidate(
        points,
        (0.0, 0.0, 0.90),
        minimum_plane_inlier_ratio=0.45,
        **arguments,
    )
    relaxed = validate_tabletop_candidate(
        points,
        (0.0, 0.0, 0.90),
        minimum_plane_inlier_ratio=0.30,
        **arguments,
    )
    outside_table = validate_tabletop_candidate(
        points,
        (0.30, 0.0, 0.90),
        minimum_plane_inlier_ratio=0.30,
        **arguments,
    )

    assert strict.reason is not None
    assert strict.reason.startswith("plane ratio=")
    assert relaxed.reason is None
    assert outside_table.reason is not None
    assert outside_table.reason.startswith("outside support hull")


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


# --- guards against detections that only fit a table BEHIND the target table --

def _table_ring(near_depth, far_depth, point_count=400):
    """Support-ring samples from a near band and a far band of tabletop."""
    rng = np.random.default_rng(0)
    near = np.column_stack(
        (
            rng.uniform(-0.6, 0.6, point_count),
            rng.uniform(-0.4, 0.4, point_count),
            np.full(point_count, near_depth) + rng.normal(0.0, 0.002, point_count),
        )
    )
    far = np.column_stack(
        (
            rng.uniform(-0.6, 0.6, point_count),
            rng.uniform(-0.4, 0.4, point_count),
            np.full(point_count, far_depth) + rng.normal(0.0, 0.002, point_count),
        )
    )
    return np.vstack((near, far))


_NEAREST_KWARGS = dict(
    plane_distance_threshold=0.015,
    maximum_tilt_degrees=20.0,
    minimum_plane_inliers=50,
    minimum_plane_inlier_ratio=0.45,
    minimum_object_height=0.015,
    maximum_object_height=0.65,
    minimum_hull_area=0.002,
    hull_margin=0.005,
    cluster_separation=0.10,
    cluster_minimum_pixels=40,
)


def test_two_depth_clusters_are_split_by_separation():
    depths = np.concatenate((np.full(60, 1.00), np.full(60, 1.50)))
    clusters = split_depth_clusters(depths, 0.10, 40)
    assert len(clusters) == 2
    assert clusters[0] == pytest.approx(1.00)
    assert clusters[1] == pytest.approx(1.50)


def test_single_surface_yields_one_cluster():
    depths = np.full(120, 1.20) + np.linspace(-0.02, 0.02, 120)
    assert len(split_depth_clusters(depths, 0.10, 40)) == 1


def test_candidate_on_far_table_is_rejected_by_nearest_plane():
    # The neighbourhood contains the surface the candidate stands on (1.40 m)
    # plus the nearer, target table (1.00 m). Both are fronto-parallel, so the
    # existing guard happily validates the candidate against the farther one.
    ring = _table_ring(1.00, 1.40)
    far_candidate = (0.0, 0.0, 1.40)

    reason = nearest_support_plane_rejection_reason(
        ring, far_candidate, (0.0, 0.0, -1.0), 1.40, **_NEAREST_KWARGS
    )

    assert reason is not None
    assert "nearest support plane (1.00m" in reason


def test_candidate_on_target_table_passes_nearest_plane_guard():
    ring = _table_ring(1.00, 1.40)
    # a 6 cm tall object standing on the target table
    near_candidate = (0.0, 0.0, 0.94)

    reason = nearest_support_plane_rejection_reason(
        ring, near_candidate, (0.0, 0.0, -1.0), 1.00, **_NEAREST_KWARGS
    )

    assert reason is None


def test_single_surface_neighbourhood_is_left_to_the_existing_plane_guard():
    ring = _table_ring(1.00, 1.00)
    reason = nearest_support_plane_rejection_reason(
        ring, (0.0, 0.0, 1.00), (0.0, 0.0, -1.0), 1.00, **_NEAREST_KWARGS
    )
    assert reason is None


def test_contact_point_behind_the_support_plane_is_rejected():
    # Supporting plane tilted 36.9 degrees to the optical axis and placed so
    # that the detection ray meets it at 0.714 m of optical depth. A box on a
    # surface further back reports 1.20 m along the same ray and is therefore
    # clearly behind the surface it pretends to stand on.
    normal = (0.6, 0.0, 0.8)
    ray = (0.6, -0.1333, 1.0)
    ray_unit = np.asarray(ray) / np.linalg.norm(ray)
    # a point on the ray with 0.714 m of optical depth lies on the plane
    plane = (0.7143 / ray_unit[2] * ray_unit, normal)

    reason = penetration_rejection_reason(plane, ray, 1.20, 0.10)

    assert reason is not None
    assert "behind support plane" in reason


def test_contact_point_on_the_support_plane_is_accepted():
    normal = (0.6, 0.0, 0.8)
    ray = (0.6, -0.1333, 1.0)
    ray_unit = np.asarray(ray) / np.linalg.norm(ray)
    plane = (0.7143 / ray_unit[2] * ray_unit, normal)

    assert penetration_rejection_reason(plane, ray, 0.7143, 0.10) is None
    # a real object's visible surface is slightly in front of its plane
    assert penetration_rejection_reason(plane, ray, 0.65, 0.10) is None
    # ... and a few centimetres of grazing tolerance do not create a reject
    assert penetration_rejection_reason(plane, ray, 0.80, 0.10) is None
    # a genuine object's visible surface is slightly in front of the plane
    assert penetration_rejection_reason(plane, (0.0, 0.0, 1.0), 0.96, 0.10) is None
    # grazing tolerance: a few centimetres are not treated as a second table
    assert penetration_rejection_reason(plane, (0.0, 0.0, 1.0), 1.08, 0.10) is None


def test_penetration_guard_is_inert_without_a_plane_or_depth():
    ray = (0.0, 0.1267, 1.0)
    assert penetration_rejection_reason(None, ray, 2.20, 0.10) is None
    plane = ((0.0, 0.979, 1.00), (0.0, 1.0, 0.0))
    assert penetration_rejection_reason(plane, ray, float("nan"), 0.10) is None
    assert penetration_rejection_reason(plane, ray, 0.0, 0.10) is None


def test_nearer_surface_under_the_contact_point_is_rejected():
    # 60x60 frame: the object occupies rows 20-26 at 1.60 m, the target table
    # below it is at 1.00 m - the classic "box seen over the table's far edge".
    depth = np.full((60, 60), 1.00, dtype=np.float32)
    depth[20:27, 20:40] = 1.60

    reason = occlusion_step_rejection_reason(
        depth, "32FC1", (20, 20, 40, 27), 1.60, 0.25
    )

    assert reason is not None
    assert "nearer surface" in reason


def test_object_standing_on_the_target_table_has_no_occlusion_step():
    depth = np.full((60, 60), 1.00, dtype=np.float32)
    depth[20:40, 20:40] = 0.90  # object body in front of the table
    depth[40:60, :] = 1.05      # table surface continues below the object

    reason = occlusion_step_rejection_reason(
        depth, "32FC1", (20, 20, 40, 40), 0.90, 0.25
    )

    assert reason is None


def test_occlusion_step_guard_ignores_frames_without_enough_pixels():
    depth = np.ones((8, 8), dtype=np.float32)
    assert occlusion_step_rejection_reason(
        depth, "32FC1", (2, 6, 4, 7), 1.60, 0.25
    ) is None


def test_occlusion_step_guard_is_inert_when_the_box_touches_the_image_bottom():
    # A detection whose lower edge is the image bottom has no rows underneath;
    # the guard must fail open instead of rejecting every bottom-edge box.
    depth = np.full((40, 40), 1.00, dtype=np.float32)
    assert occlusion_step_rejection_reason(
        depth, "32FC1", (10, 20, 30, 40), 1.60, 0.25
    ) is None


def test_occlusion_step_guard_ignores_small_grazing_steps():
    # 10 cm of extra depth right below the contact point is a tabletop edge or
    # an object base, not a second table half a metre behind.
    depth = np.full((60, 60), 1.00, dtype=np.float32)
    depth[20:27, 20:40] = 1.10
    assert occlusion_step_rejection_reason(
        depth, "32FC1", (20, 20, 40, 27), 1.10, 0.35
    ) is None
    # the same configuration rejects once the step exceeds the threshold
    depth[27:40, 20:40] = 0.60
    reason = occlusion_step_rejection_reason(
        depth, "32FC1", (20, 20, 40, 27), 1.10, 0.35
    )
    assert reason is not None
