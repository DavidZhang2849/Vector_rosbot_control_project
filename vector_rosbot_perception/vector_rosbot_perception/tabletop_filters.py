"""Depth-edge and local tabletop-plane guards for RGB-D detections."""

from dataclasses import dataclass
import math
from typing import Sequence

import numpy as np

from .depth_utils import clamp_bbox, depth_to_meters


@dataclass(frozen=True)
class TabletopValidation:
    """Result of checking whether a 3D candidate is supported by a tabletop."""

    reason: str | None
    object_height: float | None = None
    plane_inlier_ratio: float = 0.0
    hull_area: float = 0.0


def combined_support_rejection_reason(
    clearance: float | None,
    minimum_clearance: float,
    table_plane_enabled: bool,
    table_validation: TabletopValidation | None = None,
) -> str | None:
    """Combine the legacy clearance hint with authoritative plane evidence.

    A low or negative ring clearance is final only when plane validation is
    disabled. With the plane guard enabled, an accepted tabletop/hull result
    overrides the clearance anomaly; rejection requires the plane check to fail.
    """
    surface_reason = None
    if clearance is not None and clearance < minimum_clearance:
        surface_reason = (
            f"surface clearance={clearance:.3f}m<{minimum_clearance:.3f}m"
        )
    if not table_plane_enabled:
        return surface_reason
    if table_validation is None:
        return "table validation unavailable"
    if table_validation.reason is None:
        return None
    if surface_reason is not None:
        return f"{surface_reason}; {table_validation.reason}"
    return table_validation.reason


def _expanded_bounds(
    bbox: Sequence[float], image_width: int, image_height: int, scale: float
) -> tuple[int, int, int, int] | None:
    bounds = clamp_bbox(*bbox, image_width, image_height)
    if bounds is None or scale <= 1.0:
        return None
    left, top, right, bottom = bounds
    center_x = (left + right) / 2.0
    center_y = (top + bottom) / 2.0
    width = max((right - left) + 2, round((right - left) * scale))
    height = max((bottom - top) + 2, round((bottom - top) * scale))
    return clamp_bbox(
        center_x - width / 2.0,
        center_y - height / 2.0,
        center_x + width / 2.0,
        center_y + height / 2.0,
        image_width,
        image_height,
    )


def _ring_depth_pixels(
    depth_image: np.ndarray,
    encoding: str,
    bbox: Sequence[float],
    minimum_depth: float,
    maximum_depth: float,
    ring_scale: float,
    sample_step: int = 1,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return valid depths and image coordinates from outside a detection box."""
    empty = np.empty(0, dtype=np.float64)
    if depth_image.ndim != 2 or len(bbox) != 4:
        return empty, empty, empty
    bounds = clamp_bbox(*bbox, depth_image.shape[1], depth_image.shape[0])
    expanded = _expanded_bounds(
        bbox, depth_image.shape[1], depth_image.shape[0], ring_scale
    )
    if bounds is None or expanded is None:
        return empty, empty, empty

    step = max(1, int(sample_step))
    outer_left, outer_top, outer_right, outer_bottom = expanded
    region = depth_to_meters(
        depth_image[outer_top:outer_bottom:step, outer_left:outer_right:step],
        encoding,
    ).astype(np.float64, copy=False)
    rows, columns = np.indices(region.shape)
    image_u = outer_left + columns * step
    image_v = outer_top + rows * step
    left, top, right, bottom = bounds
    outside_box = ~(
        (image_u >= left)
        & (image_u < right)
        & (image_v >= top)
        & (image_v < bottom)
    )
    valid = (
        outside_box
        & np.isfinite(region)
        & (region > 0.0)
        & (region >= minimum_depth)
        & (region <= maximum_depth)
    )
    return region[valid], image_u[valid], image_v[valid]


def depth_bimodality_rejection_reason(
    depth_image: np.ndarray,
    encoding: str,
    bbox: Sequence[float],
    minimum_depth: float,
    maximum_depth: float,
    ring_scale: float,
    minimum_pixels: int,
    minimum_separation: float,
    minimum_cluster_fraction: float,
) -> str | None:
    """Reject a support ring split into two substantial, separated depth layers.

    The detection box itself is excluded so a legitimate object/table depth
    difference does not trigger this guard. A table edge, in contrast, divides
    the surrounding ring into a near tabletop and a far background layer.
    """
    values, _, _ = _ring_depth_pixels(
        depth_image,
        encoding,
        bbox,
        minimum_depth,
        maximum_depth,
        ring_scale,
    )
    required = max(2, int(minimum_pixels))
    fraction = min(0.49, max(0.01, float(minimum_cluster_fraction)))
    if values.size < required:
        return None

    ordered = np.sort(values)
    cluster_size = max(1, int(math.ceil(ordered.size * fraction)))
    if cluster_size * 2 > ordered.size:
        return None
    gaps = np.diff(ordered)
    first_gap = cluster_size - 1
    last_gap_exclusive = ordered.size - cluster_size
    eligible = gaps[first_gap:last_gap_exclusive]
    if eligible.size == 0:
        return None
    relative_index = int(np.argmax(eligible))
    split_index = first_gap + relative_index
    gap = float(gaps[split_index])
    if gap < minimum_separation:
        return None

    near_count = split_index + 1
    far_count = ordered.size - near_count
    return (
        f"gap={gap:.3f}m; near={near_count / ordered.size:.2f}; "
        f"far={far_count / ordered.size:.2f}"
    )


def support_ring_point_cloud(
    depth_image: np.ndarray,
    encoding: str,
    bbox: Sequence[float],
    minimum_depth: float,
    maximum_depth: float,
    ring_scale: float,
    sample_step: int,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
) -> np.ndarray:
    """Back-project a sampled support ring into the camera optical frame."""
    if fx <= 0.0 or fy <= 0.0:
        return np.empty((0, 3), dtype=np.float64)
    depths, image_u, image_v = _ring_depth_pixels(
        depth_image,
        encoding,
        bbox,
        minimum_depth,
        maximum_depth,
        ring_scale,
        sample_step,
    )
    if depths.size == 0:
        return np.empty((0, 3), dtype=np.float64)
    x = (image_u.astype(np.float64) - cx) * depths / fx
    y = (image_v.astype(np.float64) - cy) * depths / fy
    return np.column_stack((x, y, depths))


def target_up_in_source_frame(
    quaternion: Sequence[float],
) -> np.ndarray:
    """Express target-frame +Z in the source frame for an xyzw quaternion."""
    if len(quaternion) != 4:
        raise ValueError("quaternion must contain x, y, z, w")
    x, y, z, w = (float(value) for value in quaternion)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 0.0 or not math.isfinite(norm):
        raise ValueError("quaternion must be finite and non-zero")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    # R maps source vectors to target vectors. R.T @ target_Z is row 3 of R.
    return np.array(
        [
            2.0 * (x * z - y * w),
            2.0 * (y * z + x * w),
            1.0 - 2.0 * (x * x + y * y),
        ],
        dtype=np.float64,
    )


def _fit_table_plane(
    points: np.ndarray,
    expected_up: np.ndarray,
    distance_threshold: float,
    maximum_tilt_degrees: float,
    iterations: int,
) -> tuple[np.ndarray, np.ndarray, np.ndarray] | None:
    """Fit a plane constrained to be near-horizontal in the target frame."""
    if points.ndim != 2 or points.shape[1] != 3 or points.shape[0] < 3:
        return None
    up_norm = float(np.linalg.norm(expected_up))
    if up_norm <= 0.0 or not math.isfinite(up_norm):
        return None
    up = expected_up / up_norm
    minimum_alignment = math.cos(math.radians(maximum_tilt_degrees))
    rng = np.random.default_rng(0)
    best_mask = None
    best_count = 0

    for _ in range(max(1, int(iterations))):
        sample = points[rng.choice(points.shape[0], 3, replace=False)]
        normal = np.cross(sample[1] - sample[0], sample[2] - sample[0])
        normal_norm = float(np.linalg.norm(normal))
        if normal_norm <= 1e-9:
            continue
        normal /= normal_norm
        alignment = float(np.dot(normal, up))
        if abs(alignment) < minimum_alignment:
            continue
        if alignment < 0.0:
            normal = -normal
        distances = np.abs((points - sample[0]) @ normal)
        mask = distances <= distance_threshold
        count = int(np.count_nonzero(mask))
        if count > best_count:
            best_count = count
            best_mask = mask

    if best_mask is None or best_count < 3:
        return None
    inlier_points = points[best_mask]
    centroid = np.mean(inlier_points, axis=0)
    _, _, right_vectors = np.linalg.svd(
        inlier_points - centroid, full_matrices=False
    )
    normal = right_vectors[-1]
    if float(np.dot(normal, up)) < 0.0:
        normal = -normal
    if float(np.dot(normal, up)) < minimum_alignment:
        return None
    refined_mask = np.abs((points - centroid) @ normal) <= distance_threshold
    return centroid, normal, refined_mask


def _plane_basis(normal: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    reference = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    if abs(float(np.dot(reference, normal))) > 0.9:
        reference = np.array([0.0, 1.0, 0.0], dtype=np.float64)
    first = np.cross(normal, reference)
    first /= np.linalg.norm(first)
    second = np.cross(normal, first)
    return first, second


def convex_hull_2d(points: np.ndarray) -> np.ndarray:
    """Return the counter-clockwise convex hull of 2D points."""
    if points.ndim != 2 or points.shape[1] != 2 or points.shape[0] < 3:
        return np.empty((0, 2), dtype=np.float64)
    unique = sorted(set(map(tuple, np.asarray(points, dtype=np.float64))))
    if len(unique) < 3:
        return np.empty((0, 2), dtype=np.float64)

    def cross(origin, first, second):
        return (first[0] - origin[0]) * (second[1] - origin[1]) - (
            first[1] - origin[1]
        ) * (second[0] - origin[0])

    lower = []
    for point in unique:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], point) <= 0.0:
            lower.pop()
        lower.append(point)
    upper = []
    for point in reversed(unique):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], point) <= 0.0:
            upper.pop()
        upper.append(point)
    return np.asarray(lower[:-1] + upper[:-1], dtype=np.float64)


def _polygon_area(polygon: np.ndarray) -> float:
    return abs(
        float(
            np.dot(polygon[:, 0], np.roll(polygon[:, 1], -1))
            - np.dot(polygon[:, 1], np.roll(polygon[:, 0], -1))
        )
    ) / 2.0


def _inside_convex_hull(
    point: np.ndarray, hull: np.ndarray, minimum_margin: float
) -> bool:
    if hull.shape[0] < 3:
        return False
    margin = max(0.0, float(minimum_margin))
    for index, start in enumerate(hull):
        end = hull[(index + 1) % hull.shape[0]]
        edge = end - start
        edge_length = float(np.linalg.norm(edge))
        if edge_length <= 1e-9:
            continue
        signed_distance = (
            edge[0] * (point[1] - start[1])
            - edge[1] * (point[0] - start[0])
        ) / edge_length
        if signed_distance < margin:
            return False
    return True


def validate_tabletop_candidate(
    support_points: np.ndarray,
    candidate_point: Sequence[float],
    expected_up: Sequence[float],
    plane_distance_threshold: float,
    maximum_tilt_degrees: float,
    minimum_plane_inliers: int,
    minimum_plane_inlier_ratio: float,
    minimum_object_height: float,
    maximum_object_height: float,
    minimum_hull_area: float,
    hull_margin: float,
    ransac_iterations: int = 48,
) -> TabletopValidation:
    """Validate height and footprint against a locally fitted tabletop plane."""
    points = np.asarray(support_points, dtype=np.float64)
    candidate = np.asarray(candidate_point, dtype=np.float64)
    up = np.asarray(expected_up, dtype=np.float64)
    if candidate.shape != (3,) or not np.all(np.isfinite(candidate)):
        return TabletopValidation("candidate point is invalid")
    if up.shape != (3,) or not np.all(np.isfinite(up)):
        return TabletopValidation("expected up vector is invalid")
    if points.ndim == 2 and points.shape[1:] == (3,):
        points = points[np.all(np.isfinite(points), axis=1)]
    required_inliers = max(3, int(minimum_plane_inliers))
    if points.ndim != 2 or points.shape[1:] != (3,) or points.shape[0] < required_inliers:
        return TabletopValidation(
            f"support={points.shape[0] if points.ndim == 2 else 0}<{required_inliers}"
        )

    fitted = _fit_table_plane(
        points,
        up,
        max(1e-4, float(plane_distance_threshold)),
        max(0.0, min(89.0, float(maximum_tilt_degrees))),
        ransac_iterations,
    )
    if fitted is None:
        return TabletopValidation("no horizontal support plane")
    centroid, normal, inlier_mask = fitted
    inliers = points[inlier_mask]
    inlier_ratio = inliers.shape[0] / float(points.shape[0])
    if inliers.shape[0] < required_inliers:
        return TabletopValidation(
            f"plane inliers={inliers.shape[0]}<{required_inliers}",
            plane_inlier_ratio=inlier_ratio,
        )
    if inlier_ratio < minimum_plane_inlier_ratio:
        return TabletopValidation(
            f"plane ratio={inlier_ratio:.2f}<{minimum_plane_inlier_ratio:.2f}",
            plane_inlier_ratio=inlier_ratio,
        )

    object_height = float(np.dot(candidate - centroid, normal))
    if object_height < minimum_object_height:
        return TabletopValidation(
            f"plane height={object_height:.3f}<{minimum_object_height:.3f}",
            object_height,
            inlier_ratio,
        )
    if maximum_object_height > 0.0 and object_height > maximum_object_height:
        return TabletopValidation(
            f"plane height={object_height:.3f}>{maximum_object_height:.3f}",
            object_height,
            inlier_ratio,
        )

    first_axis, second_axis = _plane_basis(normal)
    relative_inliers = inliers - centroid
    projected_inliers = np.column_stack(
        (relative_inliers @ first_axis, relative_inliers @ second_axis)
    )
    hull = convex_hull_2d(projected_inliers)
    if hull.shape[0] < 3:
        return TabletopValidation(
            "support hull is degenerate", object_height, inlier_ratio
        )
    hull_area = _polygon_area(hull)
    if hull_area < minimum_hull_area:
        return TabletopValidation(
            f"hull area={hull_area:.4f}<{minimum_hull_area:.4f}",
            object_height,
            inlier_ratio,
            hull_area,
        )
    relative_candidate = candidate - centroid
    projected_candidate = np.array(
        [
            float(np.dot(relative_candidate, first_axis)),
            float(np.dot(relative_candidate, second_axis)),
        ]
    )
    if not _inside_convex_hull(projected_candidate, hull, hull_margin):
        return TabletopValidation(
            f"outside support hull margin={hull_margin:.3f}m",
            object_height,
            inlier_ratio,
            hull_area,
        )
    return TabletopValidation(None, object_height, inlier_ratio, hull_area)
