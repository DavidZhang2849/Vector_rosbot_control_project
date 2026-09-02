"""Small ROS-independent helpers so deduplication is easy to unit test."""

import math
from typing import Iterable, Sequence


def normalize_class_name(name: str) -> str:
    """Use one spelling at module boundaries."""
    return "_".join(name.strip().lower().split())


def distance_3d(first: Sequence[float], second: Sequence[float]) -> float:
    return math.sqrt(sum((a - b) ** 2 for a, b in zip(first, second)))


def nearest_index(
    known_positions: Iterable[Sequence[float]],
    candidate: Sequence[float],
    maximum_distance: float,
):
    """Return the nearest match inside maximum_distance, or None."""
    best_index = None
    best_distance = maximum_distance
    for index, position in enumerate(known_positions):
        distance = distance_3d(position, candidate)
        if distance <= best_distance:
            best_index = index
            best_distance = distance
    return best_index
