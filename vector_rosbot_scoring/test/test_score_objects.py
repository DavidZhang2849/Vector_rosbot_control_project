import pytest

from vector_rosbot_scoring.score_objects import (
    normalize_classes,
    split_application_and_ros_args,
)


def test_normalize_classes_requires_exactly_three_distinct_names():
    assert normalize_classes(" Apple, coke can,bowl ") == [
        "apple",
        "coke_can",
        "bowl",
    ]
    with pytest.raises(ValueError, match="exactly three"):
        normalize_classes("apple,coke_can")
    with pytest.raises(ValueError, match="exactly three"):
        normalize_classes("apple,apple,bowl")


def test_ros_arguments_are_kept_out_of_application_parser():
    application, ros = split_application_and_ros_args(
        ["apple,bowl,coke_can", "--group-number", "2", "--ros-args", "-p", "x:=1"]
    )
    assert application == ["apple,bowl,coke_can", "--group-number", "2"]
    assert ros == ["--ros-args", "-p", "x:=1"]
