import json
from pathlib import Path

import pytest
import rclpy
from std_msgs.msg import String
from vector_rosbot_interfaces.msg import DetectedObject, DetectedObjectArray

from vector_rosbot_scoring.score_objects import (
    ScoreObjects,
    normalize_classes,
    parse_sequence_status,
    split_application_and_ros_args,
)


CONFIG = Path(__file__).parents[1] / "config" / "living_room_corners.yaml"


def test_normalize_classes_accepts_any_positive_number_of_unique_names():
    assert normalize_classes("apple") == ["apple"]
    assert normalize_classes(" Apple, coke can,bowl ") == [
        "apple",
        "coke_can",
        "bowl",
    ]
    assert normalize_classes("apple,bowl,coke_can,banana") == [
        "apple",
        "bowl",
        "coke_can",
        "banana",
    ]


def test_normalize_classes_rejects_empty_or_repeated_names():
    with pytest.raises(ValueError, match="non-empty"):
        normalize_classes("")
    with pytest.raises(ValueError, match="non-empty"):
        normalize_classes("apple,,bowl")
    with pytest.raises(ValueError, match="must not be repeated"):
        normalize_classes("apple,apple,bowl")
    with pytest.raises(ValueError, match="coke_can"):
        normalize_classes("coke can,coke_can")


def test_sequence_status_parser_preserves_named_checkpoint():
    assert parse_sequence_status(
        "observation_complete:living_room_scantable_4.2"
    ) == ("observation_complete", "living_room_scantable_4.2")


def test_checkpoint_freezes_coordinates_and_ignores_later_vision(tmp_path):
    rclpy.init()
    node = ScoreObjects(
        classes=["apple", "bowl"],
        group_number=17,
        output_directory=tmp_path,
        scorer_path=tmp_path / "unused_scorer.py",
        ground_truth_path=tmp_path / "unused_truth.json",
        corners_path=CONFIG,
        freeze_waypoint="living_room_scantable_4.2",
        run_scorer=False,
    )
    node.targets_set = True

    def objects_at(x):
        message = DetectedObjectArray()
        message.header.frame_id = "map"
        detected = DetectedObject()
        detected.class_name = "apple"
        detected.pose.position.x = x
        detected.pose.position.y = 2.0
        message.objects = [detected]
        return message

    try:
        node._on_objects(objects_at(1.0))
        node._on_navigation_status(
            String(data="observation_complete:living_room_scantable_4.1")
        )
        assert not (tmp_path / "17_answer.json").exists()

        node._on_navigation_status(
            String(data="observation_complete:living_room_scantable_4.2")
        )
        node._on_objects(objects_at(9.0))

        document = json.loads(
            (tmp_path / "17_answer.json").read_text(encoding="utf-8")
        )
        assert document["objects"] == {
            "apple": [{"x": 1.0, "y": 2.0}],
            "bowl": [],
        }
        assert node.frozen_objects == [("apple", 1.0, 2.0)]
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_ros_arguments_are_kept_out_of_application_parser():
    application, ros = split_application_and_ros_args(
        ["apple,bowl,coke_can", "--group-number", "2", "--ros-args", "-p", "x:=1"]
    )
    assert application == ["apple,bowl,coke_can", "--group-number", "2"]
    assert ros == ["--ros-args", "-p", "x:=1"]
