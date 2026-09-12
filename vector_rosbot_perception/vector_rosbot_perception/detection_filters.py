"""ROS-independent guards for rejecting implausible 2D detections."""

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
