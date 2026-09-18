import rclpy
from rclpy.parameter import Parameter
from vector_rosbot_interfaces.msg import DetectedObject, DetectedObjectArray
from vector_rosbot_interfaces.srv import SetTaskTargets

from vector_rosbot_perception.object_counter import ObjectCounter


def _detection(
    tracking_id: str,
    x: float,
    y: float,
    confidence: float = 0.95,
    class_name: str = "apple",
) -> DetectedObject:
    detected = DetectedObject()
    detected.tracking_id = tracking_id
    detected.class_name = class_name
    detected.confidence = confidence
    detected.pose.position.x = x
    detected.pose.position.y = y
    detected.pose.orientation.w = 1.0
    return detected


def test_overlapping_boxes_in_one_image_are_only_one_observation():
    rclpy.init()
    node = ObjectCounter(
        parameter_overrides=[
            Parameter("target_classes", value=["apple"]),
            Parameter("minimum_observations", value=3),
            Parameter("deduplication_distance", value=0.12),
        ]
    )
    try:
        frame = DetectedObjectArray()
        frame.header.frame_id = "map"
        frame.objects = [
            _detection("box_a", 1.00, 2.00),
            _detection("box_b", 1.02, 2.01),
        ]
        node._on_detections(frame)

        assert len(node.tracked["apple"]) == 1
        assert node.tracked["apple"][0]["observations"] == 1

        frame.objects = [_detection("box_c", 1.01, 2.00)]
        node._on_detections(frame)
        assert node.tracked["apple"][0]["observations"] == 2
        assert node._confirmed_tracks("apple") == []
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_confidence_threshold_is_inclusive_and_requires_five_frames():
    rclpy.init()
    node = ObjectCounter(
        parameter_overrides=[
            Parameter("target_classes", value=["apple"]),
        ]
    )
    try:
        frame = DetectedObjectArray()
        frame.header.frame_id = "map"
        frame.objects = [
            _detection("at_threshold", 0.0, 0.0, confidence=0.90),
            _detection("below_threshold", 2.0, 0.0, confidence=0.8999),
        ]
        node._on_detections(frame)

        assert node.minimum_confidence == 0.90
        assert node.minimum_observations == 5
        assert node.deduplication_distance == 0.12
        assert len(node.tracked["apple"]) == 1
        assert node.tracked["apple"][0]["tracking_id"] == "at_threshold"
        assert node._confirmed_tracks("apple") == []

        next_frame = DetectedObjectArray()
        next_frame.header.frame_id = "map"
        next_frame.objects = [
            _detection("maximum_drift", 0.12, 0.0, confidence=0.92)
        ]
        node._on_detections(next_frame)

        assert len(node.tracked["apple"]) == 1
        assert node.tracked["apple"][0]["observations"] == 2
        assert node._confirmed_tracks("apple") == []

        third_frame = DetectedObjectArray()
        third_frame.header.frame_id = "map"
        third_frame.objects = [
            _detection("third_observation", 0.0, 0.0, confidence=0.93)
        ]
        node._on_detections(third_frame)

        assert len(node.tracked["apple"]) == 1
        assert node.tracked["apple"][0]["observations"] == 3
        assert node._confirmed_tracks("apple") == []

        fourth_frame = DetectedObjectArray()
        fourth_frame.header.frame_id = "map"
        fourth_frame.objects = [
            _detection("fourth_observation", 0.02, 0.0, confidence=0.94)
        ]
        node._on_detections(fourth_frame)

        assert node.tracked["apple"][0]["observations"] == 4
        assert node._confirmed_tracks("apple") == []

        fifth_frame = DetectedObjectArray()
        fifth_frame.header.frame_id = "map"
        fifth_frame.objects = [
            _detection("fifth_observation", 0.01, 0.0, confidence=0.95)
        ]
        node._on_detections(fifth_frame)

        assert node.tracked["apple"][0]["observations"] == 5
        assert len(node._confirmed_tracks("apple")) == 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_same_position_uses_highest_confidence_across_predicted_classes():
    rclpy.init()
    node = ObjectCounter(
        parameter_overrides=[
            Parameter("target_classes", value=["apple", "bowl"]),
            Parameter("minimum_observations", value=2),
        ]
    )
    try:
        first_frame = DetectedObjectArray()
        first_frame.header.frame_id = "map"
        # Deliberately put the weaker candidate first; processing must still
        # choose the strongest candidate in this coordinate neighbourhood.
        first_frame.objects = [
            _detection("weak_bowl", 1.01, 2.00, 0.93, "bowl"),
            _detection("strong_apple", 1.00, 2.00, 0.97, "apple"),
        ]
        node._on_detections(first_frame)

        assert len(node.tracked["apple"]) == 1
        assert node.tracked["bowl"] == []
        assert node.tracked["apple"][0]["observations"] == 1
        assert node.tracked["apple"][0]["confidence"] == 0.97

        weaker_later = DetectedObjectArray()
        weaker_later.header.frame_id = "map"
        weaker_later.objects = [
            _detection("later_bowl", 1.04, 2.00, 0.94, "bowl")
        ]
        node._on_detections(weaker_later)

        track = node.tracked["apple"][0]
        assert track["observations"] == 2
        assert track["confidence"] == 0.97
        assert track["position"][:2] == (1.00, 2.00)
        assert len(node._confirmed_tracks("apple")) == 1

        strongest_later = DetectedObjectArray()
        strongest_later.header.frame_id = "map"
        strongest_later.objects = [
            _detection("best_bowl", 1.03, 2.00, 0.99, "bowl")
        ]
        node._on_detections(strongest_later)

        assert node.tracked["apple"] == []
        assert len(node.tracked["bowl"]) == 1
        winner = node.tracked["bowl"][0]
        assert winner["observations"] == 3
        assert winner["confidence"] == 0.99
        assert winner["position"][:2] == (1.03, 2.00)
        assert len(node._confirmed_tracks("bowl")) == 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_setting_targets_retains_already_observed_requested_classes():
    rclpy.init()
    node = ObjectCounter(
        parameter_overrides=[
            Parameter("target_classes", value=[""]),
            Parameter("minimum_observations", value=1),
        ]
    )
    try:
        frame = DetectedObjectArray()
        frame.header.frame_id = "map"
        frame.objects = [
            _detection("apple_seen", 1.0, 2.0, class_name="apple"),
            _detection("banana_seen", 2.0, 2.0, class_name="banana"),
        ]
        node._on_detections(frame)

        request = SetTaskTargets.Request()
        request.target_classes = ["apple", "coke_can"]
        response = SetTaskTargets.Response()
        node._set_targets(request, response)

        assert response.accepted
        assert len(node.tracked["apple"]) == 1
        assert node.tracked["apple"][0]["tracking_id"] == "apple_seen"
        assert node.tracked["banana"] == []
        assert node.tracked["coke_can"] == []
    finally:
        node.destroy_node()
        rclpy.shutdown()
