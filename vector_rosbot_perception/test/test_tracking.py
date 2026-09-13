import pytest

from vector_rosbot_perception.tracking import (
    distance_2d,
    distance_3d,
    nearest_index,
    nearest_planar_index,
    normalize_class_name,
)


def test_normalize_class_name():
    assert normalize_class_name(" Windex  Bottle ") == "windex_bottle"


def test_distance_and_nearest():
    assert distance_3d((0.0, 0.0, 0.0), (0.03, 0.04, 0.0)) == 0.05
    assert nearest_index([(0.0, 0.0, 0.0)], (0.03, 0.04, 0.0), 0.08) == 0
    assert nearest_index([(0.0, 0.0, 0.0)], (1.0, 0.0, 0.0), 0.08) is None


def test_planar_matching_ignores_unstable_height():
    known = [(1.0, 2.0, 0.72)]
    candidate = (1.03, 2.04, 1.10)

    assert distance_2d(known[0], candidate) == pytest.approx(0.05)
    assert nearest_planar_index(known, candidate, 0.12) == 0
