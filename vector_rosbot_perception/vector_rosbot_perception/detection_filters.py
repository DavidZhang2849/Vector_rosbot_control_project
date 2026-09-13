"""ROS-independent guards for rejecting implausible 2D detections."""

import math
from typing import Sequence


def bbox_size_ratios(
    bbox: Sequence[int], image_width: int, image_height: int
) -> tuple[float, float, float]:
    """Return bounding-box area, width and height as fractions of the image."""
    if len(bbox) != 4 or image_width <= 0 or image_height <= 0:
        raise ValueError("bbox and positive image dimensions are required")
    left, top, right, bottom = (int(value) for value in bbox)
    if right <= left or bottom <= top:
        raise ValueError("bbox must have positive width and height")
    width_ratio = (right - left) / float(image_width)
    height_ratio = (bottom - top) / float(image_height)
    return width_ratio * height_ratio, width_ratio, height_ratio


def bbox_geometry_rejection_reason(
    bbox: Sequence[int],
    image_width: int,
    image_height: int,
    maximum_area_ratio: float,
    maximum_width_ratio: float,
    maximum_height_ratio: float,
) -> str | None:
    """Explain why a box is too large to be a competition object, if it is."""
    area_ratio, width_ratio, height_ratio = bbox_size_ratios(
        bbox, image_width, image_height
    )
    limits = (
        ("area", area_ratio, maximum_area_ratio),
        ("width", width_ratio, maximum_width_ratio),
        ("height", height_ratio, maximum_height_ratio),
    )
    for name, value, maximum in limits:
        if maximum > 0.0 and value > maximum:
            return f"{name}={value:.3f}>{maximum:.3f}"
    return None


def height_rejection_reason(
    height: float, minimum_height: float, maximum_height: float
) -> str | None:
    """Explain why a target-frame detection height is implausible, if it is.

    ``height`` is the ``z`` of the transformed detection point in the node's
    target frame (metres above the map origin). Objects that the competition
    places on a tabletop can never appear below the table surface, so a
    detection whose real coordinate is under the table - a table leg, the gap
    between two legs, the floor or the far background seen through that gap -
    is rejected here even when its 2D box, depth and support ring all look
    valid. A bound that is not positive disables that side of the window, so
    ``maximum_height = 0.0`` keeps every detection above the lower bound.
    """
    if not math.isfinite(height):
        return "height is not finite"
    if minimum_height > 0.0 and height < minimum_height:
        return f"height={height:.3f}<{minimum_height:.3f}"
    if maximum_height > 0.0 and height > maximum_height:
        return f"height={height:.3f}>{maximum_height:.3f}"
    return None
