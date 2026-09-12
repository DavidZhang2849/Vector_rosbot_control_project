"""Pure NumPy utilities for depth validation, median estimation and projection."""

import math
from typing import Sequence

import numpy as np


def depth_to_meters(depth_image: np.ndarray, encoding: str) -> np.ndarray:
    """Return a floating-point depth image in metres for supported ROS encodings."""
    encoding = encoding.upper()
    if encoding == "16UC1":
        return depth_image.astype(np.float32, copy=False) / 1000.0
    if encoding == "32FC1":
        return depth_image.astype(np.float32, copy=False)
    raise ValueError(
        f"Unsupported depth encoding {encoding!r}; expected 16UC1 or 32FC1"
    )


def clamp_bbox(
    xmin: float, ymin: float, xmax: float, ymax: float, width: int, height: int
) -> tuple[int, int, int, int] | None:
    """Clamp an xyxy box to image bounds, returning an exclusive upper bound."""
    if width <= 0 or height <= 0:
        return None
    left = max(0, min(width, math.floor(xmin)))
    top = max(0, min(height, math.floor(ymin)))
    right = max(0, min(width, math.ceil(xmax)))
    bottom = max(0, min(height, math.ceil(ymax)))
    if right <= left or bottom <= top:
        return None
    return left, top, right, bottom


def center_roi(
    depth_image: np.ndarray,
    bbox: Sequence[float],
    roi_scale: float = 0.50,
) -> tuple[np.ndarray, tuple[int, int, int, int]] | None:
    """Extract the central portion of a detection box after robust bounds clipping."""
    if depth_image.ndim != 2 or len(bbox) != 4 or not 0.0 < roi_scale <= 1.0:
        return None
    bounds = clamp_bbox(*bbox, depth_image.shape[1], depth_image.shape[0])
    if bounds is None:
        return None
    left, top, right, bottom = bounds
    roi_width = max(1, round((right - left) * roi_scale))
    roi_height = max(1, round((bottom - top) * roi_scale))
    center_x = (left + right) / 2.0
    center_y = (top + bottom) / 2.0
    roi_left = max(left, min(right - roi_width, round(center_x - roi_width / 2.0)))
    roi_top = max(top, min(bottom - roi_height, round(center_y - roi_height / 2.0)))
    roi_right = roi_left + roi_width
    roi_bottom = roi_top + roi_height
    return depth_image[roi_top:roi_bottom, roi_left:roi_right], (
        roi_left,
        roi_top,
        roi_right,
        roi_bottom,
    )


def median_depth_for_bbox(
    depth_image: np.ndarray,
    encoding: str,
    bbox: Sequence[float],
    minimum_depth: float,
    maximum_depth: float,
    roi_scale: float = 0.50,
) -> float | None:
    """Return robust central-ROI median depth in metres, or ``None`` if invalid."""
    roi_result = center_roi(depth_image, bbox, roi_scale)
    if roi_result is None:
        return None
    values = depth_to_meters(roi_result[0], encoding).reshape(-1)
    values = values[np.isfinite(values)]
    values = values[(values > 0.0) & (values >= minimum_depth) & (values <= maximum_depth)]
    if values.size == 0:
        return None
    return float(np.median(values))


def surface_clearance_for_bbox(
    depth_image: np.ndarray,
    encoding: str,
    bbox: Sequence[float],
    object_depth: float,
    minimum_depth: float,
    maximum_depth: float,
    ring_scale: float = 1.35,
    minimum_support_pixels: int = 50,
) -> float | None:
    """Estimate how far a detection protrudes from its local supporting surface.

    The support depth is the median valid depth in an expanded ring immediately
    outside the detection box.  A real object viewed from above is closer to the
    camera than that ring, so ``support_depth - object_depth`` is positive.  A
    false detection covering a flat table normally has clearance near zero.

    This is deliberately local: no fixed table height is assumed, so detections
    on several tables at different heights are handled independently.  ``None``
    means that the surrounding ring did not contain enough valid depth samples;
    callers should fail open rather than discard an object near an image edge.
    """
    if (
        depth_image.ndim != 2
        or len(bbox) != 4
        or not math.isfinite(object_depth)
        or object_depth <= 0.0
        or ring_scale <= 1.0
        or minimum_support_pixels < 1
    ):
        return None

    bounds = clamp_bbox(*bbox, depth_image.shape[1], depth_image.shape[0])
    if bounds is None:
        return None
    left, top, right, bottom = bounds
    width = right - left
    height = bottom - top
    expanded_width = max(width + 2, round(width * ring_scale))
    expanded_height = max(height + 2, round(height * ring_scale))
    center_x = (left + right) / 2.0
    center_y = (top + bottom) / 2.0
    expanded = clamp_bbox(
        center_x - expanded_width / 2.0,
        center_y - expanded_height / 2.0,
        center_x + expanded_width / 2.0,
        center_y + expanded_height / 2.0,
        depth_image.shape[1],
        depth_image.shape[0],
    )
    if expanded is None:
        return None
    expanded_left, expanded_top, expanded_right, expanded_bottom = expanded
    region = depth_to_meters(
        depth_image[expanded_top:expanded_bottom, expanded_left:expanded_right],
        encoding,
    )
    ring_mask = np.ones(region.shape, dtype=bool)
    ring_mask[
        top - expanded_top : bottom - expanded_top,
        left - expanded_left : right - expanded_left,
    ] = False
    values = region[ring_mask]
    values = values[np.isfinite(values)]
    values = values[
        (values > 0.0) & (values >= minimum_depth) & (values <= maximum_depth)
    ]
    if values.size < minimum_support_pixels:
        return None
    return float(np.median(values) - object_depth)


def validate_aligned_dimensions(
    rgb_shape: Sequence[int], depth_shape: Sequence[int], camera_width: int, camera_height: int
) -> bool:
    """Ensure RGB, aligned depth and RGB CameraInfo describe identical pixels."""
    return (
        len(rgb_shape) >= 2
        and len(depth_shape) >= 2
        and int(rgb_shape[0]) == int(depth_shape[0]) == int(camera_height)
        and int(rgb_shape[1]) == int(depth_shape[1]) == int(camera_width)
    )


def intrinsics_from_camera_info(
    k: Sequence[float], p: Sequence[float] | None = None
) -> tuple[float, float, float, float]:
    """Read fx, fy, cx, cy from CameraInfo K, falling back to P when needed."""
    if len(k) >= 9 and float(k[0]) > 0.0 and float(k[4]) > 0.0:
        return float(k[0]), float(k[4]), float(k[2]), float(k[5])
    if p is not None and len(p) >= 12 and float(p[0]) > 0.0 and float(p[5]) > 0.0:
        return float(p[0]), float(p[5]), float(p[2]), float(p[6])
    raise ValueError("CameraInfo has invalid K and P intrinsics")


def backproject_pixel(
    u: float, v: float, depth: float, fx: float, fy: float, cx: float, cy: float
) -> tuple[float, float, float]:
    """Project one valid RGB pixel and its aligned depth into the optical frame."""
    if not math.isfinite(depth) or depth <= 0.0 or fx <= 0.0 or fy <= 0.0:
        raise ValueError("Depth and focal lengths must be finite and positive")
    return ((u - cx) * depth / fx, (v - cy) * depth / fy, depth)
