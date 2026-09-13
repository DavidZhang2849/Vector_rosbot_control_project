import rclpy
from rclpy.parameter import Parameter
from vector_rosbot_interfaces.msg import DetectedObject, DetectedObjectArray

from vector_rosbot_perception.object_counter import ObjectCounter


def _detection(
    tracking_id: str, x: float, y: float, confidence: float = 0.9
) -> DetectedObject:
    detected = DetectedObject()
    detected.tracking_id = tracking_id
    detected.class_name = "apple"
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


def test_confidence_threshold_is_inclusive_and_requires_three_frames():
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
            _detection("at_threshold", 0.0, 0.0, confidence=0.65),
            _detection("below_threshold", 2.0, 0.0, confidence=0.6499),
        ]
        node._on_detections(frame)

        assert node.minimum_confidence == 0.65
        assert node.minimum_observations == 3
        assert node.deduplication_distance == 0.12
        assert len(node.tracked["apple"]) == 1
        assert node.tracked["apple"][0]["tracking_id"] == "at_threshold"
        assert node._confirmed_tracks("apple") == []

        next_frame = DetectedObjectArray()
        next_frame.header.frame_id = "map"
        next_frame.objects = [
            _detection("maximum_drift", 0.12, 0.0, confidence=0.8)
        ]
        node._on_detections(next_frame)

        assert len(node.tracked["apple"]) == 1
        assert node.tracked["apple"][0]["observations"] == 2
        assert node._confirmed_tracks("apple") == []

        third_frame = DetectedObjectArray()
        third_frame.header.frame_id = "map"
        third_frame.objects = [
            _detection("third_observation", 0.0, 0.0, confidence=0.8)
        ]
        node._on_detections(third_frame)

        assert len(node.tracked["apple"]) == 1
        assert node.tracked["apple"][0]["observations"] == 3
        assert len(node._confirmed_tracks("apple")) == 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
