from vector_rosbot_perception.tracking import (
    distance_3d,
    nearest_index,
    normalize_class_name,
)


def test_normalize_class_name():
    assert normalize_class_name(" Windex  Bottle ") == "windex_bottle"


def test_distance_and_nearest():
    assert distance_3d((0.0, 0.0, 0.0), (0.03, 0.04, 0.0)) == 0.05
    assert nearest_index([(0.0, 0.0, 0.0)], (0.03, 0.04, 0.0), 0.08) == 0
    assert nearest_index([(0.0, 0.0, 0.0)], (1.0, 0.0, 0.0), 0.08) is None
