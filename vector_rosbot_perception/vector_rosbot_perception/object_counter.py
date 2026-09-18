"""Filter, spatially deduplicate, count, and visualize map-frame detections."""

from collections import defaultdict
from typing import DefaultDict, Dict, List

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger
from vector_rosbot_interfaces.msg import (
    DetectedObject,
    DetectedObjectArray,
    ObjectCount,
    ObjectCountArray,
)
from vector_rosbot_interfaces.srv import SetTaskTargets
from visualization_msgs.msg import Marker, MarkerArray

from .tracking import nearest_planar_index, normalize_class_name


class ObjectCounter(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("object_counter", **kwargs)
        self.declare_parameter(
            "input_topic", "/vector/perception/detections_3d"
        )
        self.declare_parameter("counts_topic", "/vector/perception/counts")
        self.declare_parameter("markers_topic", "/vector/perception/markers")
        self.declare_parameter(
            "stable_objects_topic", "/vector/perception/stable_objects"
        )
        self.declare_parameter("map_frame", "map")
        # ROS 2 cannot infer the element type of an empty array parameter.
        # A single empty string keeps this parameter typed as string[].
        self.declare_parameter("target_classes", [""])
        # Matches config/perception.yaml and the detector threshold.
        self.declare_parameter("minimum_confidence", 0.80)
        self.declare_parameter("deduplication_distance", 0.12)
        self.declare_parameter("minimum_observations", 3)

        self.map_frame = str(self.get_parameter("map_frame").value).lstrip("/")
        self.minimum_confidence = float(
            self.get_parameter("minimum_confidence").value
        )
        self.deduplication_distance = float(
            self.get_parameter("deduplication_distance").value
        )
        self.minimum_observations = max(
            1, int(self.get_parameter("minimum_observations").value)
        )
        self.target_classes = [
            normalize_class_name(name)
            for name in self.get_parameter("target_classes").value
            if normalize_class_name(name)
        ]

        self.tracked: DefaultDict[str, List[Dict]] = defaultdict(list)
        self.next_marker_id = 0

        input_topic = str(self.get_parameter("input_topic").value)
        counts_topic = str(self.get_parameter("counts_topic").value)
        markers_topic = str(self.get_parameter("markers_topic").value)
        stable_objects_topic = str(
            self.get_parameter("stable_objects_topic").value
        )
        self.subscription = self.create_subscription(
            DetectedObjectArray, input_topic, self._on_detections, 10
        )
        self.counts_publisher = self.create_publisher(
            ObjectCountArray, counts_topic, 10
        )
        self.markers_publisher = self.create_publisher(
            MarkerArray, markers_topic, 10
        )
        # This is a final accumulated result, not a sensor stream. Retain its
        # latest snapshot so an answer_writer that starts just after targets
        # are configured still receives the required empty/non-empty result.
        stable_objects_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.stable_objects_publisher = self.create_publisher(
            DetectedObjectArray, stable_objects_topic, stable_objects_qos
        )
        self.target_service = self.create_service(
            SetTaskTargets,
            "/vector/perception/set_targets",
            self._set_targets,
        )
        self.reset_service = self.create_service(
            Trigger, "/vector/perception/reset", self._reset
        )
        self.get_logger().info(
            "Counter ready. It accepts only detections already transformed to "
            f"frame '{self.map_frame}' and confirms each object after "
            f"{self.minimum_observations} observations."
        )

    def _set_targets(self, request, response):
        targets = [normalize_class_name(name) for name in request.target_classes]
        targets = list(dict.fromkeys(name for name in targets if name))
        if not targets:
            response.accepted = False
            response.message = "At least one distinct non-empty class is required."
            return response

        self.target_classes = targets
        # Keep already observed instances of the requested classes. The manual
        # scoring command may be started after navigation has begun (or even
        # just after it completed); discarding these live observations here
        # would turn an otherwise valid run into an empty answer.
        retained = defaultdict(list)
        for name in targets:
            retained[name] = list(self.tracked.get(name, []))
        self.tracked = retained
        retained_ids = [
            int(track["marker_id"])
            for tracks in retained.values()
            for track in tracks
        ]
        self.next_marker_id = max(retained_ids, default=-1) + 1
        delete_all = Marker()
        delete_all.action = Marker.DELETEALL
        self.markers_publisher.publish(MarkerArray(markers=[delete_all]))
        response.accepted = True
        response.message = f"Targets set to: {', '.join(targets)}"
        self.get_logger().info(response.message)
        self._publish_results()
        return response

    def _reset(self, request, response):
        del request
        self._clear_tracks()
        response.success = True
        response.message = "All tracked objects were cleared."
        self._publish_results()
        return response

    def _clear_tracks(self) -> None:
        self.tracked.clear()
        self.next_marker_id = 0
        delete_all = Marker()
        delete_all.action = Marker.DELETEALL
        self.markers_publisher.publish(MarkerArray(markers=[delete_all]))

    def _on_detections(self, message: DetectedObjectArray) -> None:
        incoming_frame = message.header.frame_id.lstrip("/")
        if incoming_frame != self.map_frame:
            self.get_logger().error(
                f"Rejected detections in frame '{message.header.frame_id}'. "
                f"Transform them to '{self.map_frame}' with TF2 first."
            )
            return

        changed = False
        # Process strongest detections first. Overlapping boxes, including
        # boxes with different predicted classes, represent only one physical
        # observation in a frame; the lower-confidence candidates are ignored.
        candidates = []
        for detected in message.objects:
            class_name = normalize_class_name(detected.class_name)
            if self.target_classes and class_name not in self.target_classes:
                continue
            # The configured threshold is inclusive: confidence equal to the
            # boundary is accepted for tracking and counting.
            if detected.confidence < self.minimum_confidence:
                continue
            candidates.append((float(detected.confidence), class_name, detected))

        observed_this_frame = set()
        for _, class_name, detected in sorted(
            candidates, key=lambda candidate: candidate[0], reverse=True
        ):

            position = (
                detected.pose.position.x,
                detected.pose.position.y,
                detected.pose.position.z,
            )
            references = [
                (known_class, index, track)
                for known_class, tracks in self.tracked.items()
                for index, track in enumerate(tracks)
            ]
            match = None
            if detected.tracking_id:
                match = next(
                    (
                        reference
                        for reference in references
                        if reference[2]["tracking_id"] == detected.tracking_id
                    ),
                    None,
                )
            if match is None:
                nearest = nearest_planar_index(
                    [reference[2]["position"] for reference in references],
                    position,
                    self.deduplication_distance,
                )
                if nearest is not None:
                    match = references[nearest]

            if match is None:
                known = self.tracked[class_name]
                known.append(
                    {
                        "tracking_id": detected.tracking_id,
                        "position": position,
                        "confidence": float(detected.confidence),
                        "size": (
                            detected.size.x,
                            detected.size.y,
                            detected.size.z,
                        ),
                        "observations": 1,
                        "marker_id": self.next_marker_id,
                    }
                )
                self.next_marker_id += 1
                observed_this_frame.add(known[-1]["marker_id"])
                changed = True
            else:
                matched_class, matched_index, track = match
                marker_id = int(track["marker_id"])
                if marker_id not in observed_this_frame:
                    previous_observations = track["observations"]
                    track["observations"] += 1
                    observed_this_frame.add(marker_id)
                    if (
                        previous_observations < self.minimum_observations
                        <= track["observations"]
                    ):
                        changed = True
                if detected.confidence > track["confidence"]:
                    # The highest-confidence observation owns the final class,
                    # location and marker, even when another view predicted a
                    # different class for this same physical object.
                    if matched_class != class_name:
                        self.tracked[matched_class].pop(matched_index)
                        self.tracked[class_name].append(track)
                    track["tracking_id"] = detected.tracking_id
                    track["position"] = position
                    track["confidence"] = float(detected.confidence)
                    track["size"] = (
                        detected.size.x,
                        detected.size.y,
                        detected.size.z,
                    )
                    changed = True

        if changed:
            self._publish_results(message.header.stamp)

    def _publish_results(self, stamp=None) -> None:
        now = stamp if stamp is not None else self.get_clock().now().to_msg()
        counts = ObjectCountArray()
        counts.header.frame_id = self.map_frame
        counts.header.stamp = now

        ordered_classes = self.target_classes or sorted(self.tracked)
        for class_name in ordered_classes:
            count = ObjectCount()
            count.class_name = class_name
            count.count = len(self._confirmed_tracks(class_name))
            counts.counts.append(count)
        self.counts_publisher.publish(counts)

        markers = MarkerArray()
        for class_name in ordered_classes:
            for tracked in self._confirmed_tracks(class_name):
                markers.markers.extend(
                    self._make_markers(class_name, tracked, now)
                )
        self.markers_publisher.publish(markers)
        self._publish_stable_objects(ordered_classes, now)

        if ordered_classes:
            printable = ", ".join(
                f"{name}: {len(self._confirmed_tracks(name))}"
                for name in ordered_classes
            )
            self.get_logger().info(f"RESULT {printable}")

    def _confirmed_tracks(self, class_name: str) -> List[Dict]:
        return [
            track
            for track in self.tracked[class_name]
            if track["observations"] >= self.minimum_observations
        ]

    def _publish_stable_objects(self, ordered_classes, stamp) -> None:
        """Publish only repeated, map-frame observations for answer generation."""
        stable_objects = DetectedObjectArray()
        stable_objects.header.frame_id = self.map_frame
        stable_objects.header.stamp = stamp
        for class_name in ordered_classes:
            for track in self._confirmed_tracks(class_name):
                detected = DetectedObject()
                detected.tracking_id = str(track["tracking_id"])
                detected.class_name = class_name
                detected.confidence = float(track["confidence"])
                detected.pose.position.x = float(track["position"][0])
                detected.pose.position.y = float(track["position"][1])
                detected.pose.position.z = float(track["position"][2])
                detected.pose.orientation.w = 1.0
                detected.size.x = float(track["size"][0])
                detected.size.y = float(track["size"][1])
                detected.size.z = float(track["size"][2])
                stable_objects.objects.append(detected)
        self.stable_objects_publisher.publish(stable_objects)

    def _make_markers(self, class_name, tracked, stamp):
        base_id = int(tracked["marker_id"]) * 2
        position = tracked["position"]

        sphere = Marker()
        sphere.header.frame_id = self.map_frame
        sphere.header.stamp = stamp
        sphere.ns = "detected_objects"
        sphere.id = base_id
        sphere.type = Marker.SPHERE
        sphere.action = Marker.ADD
        sphere.pose.position.x = position[0]
        sphere.pose.position.y = position[1]
        sphere.pose.position.z = position[2]
        sphere.pose.orientation.w = 1.0
        sphere.scale.x = max(0.03, float(tracked["size"][0]))
        sphere.scale.y = max(0.03, float(tracked["size"][1]))
        sphere.scale.z = max(0.03, float(tracked["size"][2]))
        sphere.color.r = 0.1
        sphere.color.g = 0.8
        sphere.color.b = 0.2
        sphere.color.a = 0.85

        label = Marker()
        label.header = sphere.header
        label.ns = "detected_object_labels"
        label.id = base_id + 1
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position.x = sphere.pose.position.x
        label.pose.position.y = sphere.pose.position.y
        label.pose.position.z = (
            sphere.pose.position.z + sphere.scale.z / 2.0 + 0.08
        )
        label.pose.orientation.w = 1.0
        label.scale.z = 0.08
        label.color.r = 1.0
        label.color.g = 1.0
        label.color.b = 1.0
        label.color.a = 1.0
        label.text = f"{class_name} ({tracked['confidence']:.2f})"
        return [sphere, label]


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ObjectCounter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
