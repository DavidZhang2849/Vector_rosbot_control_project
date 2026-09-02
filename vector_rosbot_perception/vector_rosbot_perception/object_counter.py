"""Filter, spatially deduplicate, count, and visualize map-frame detections."""

from collections import defaultdict
from typing import DefaultDict, Dict, List

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from vector_rosbot_interfaces.msg import (
    DetectedObjectArray,
    ObjectCount,
    ObjectCountArray,
)
from vector_rosbot_interfaces.srv import SetTaskTargets
from visualization_msgs.msg import Marker, MarkerArray

from .tracking import nearest_index, normalize_class_name


class ObjectCounter(Node):
    def __init__(self) -> None:
        super().__init__("object_counter")
        self.declare_parameter(
            "input_topic", "/vector/perception/detections_3d"
        )
        self.declare_parameter("counts_topic", "/vector/perception/counts")
        self.declare_parameter("markers_topic", "/vector/perception/markers")
        self.declare_parameter("map_frame", "map")
        # ROS 2 cannot infer the element type of an empty array parameter.
        # A single empty string keeps this parameter typed as string[].
        self.declare_parameter("target_classes", [""])
        self.declare_parameter("minimum_confidence", 0.60)
        self.declare_parameter("deduplication_distance", 0.08)

        self.map_frame = str(self.get_parameter("map_frame").value).lstrip("/")
        self.minimum_confidence = float(
            self.get_parameter("minimum_confidence").value
        )
        self.deduplication_distance = float(
            self.get_parameter("deduplication_distance").value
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
        self.subscription = self.create_subscription(
            DetectedObjectArray, input_topic, self._on_detections, 10
        )
        self.counts_publisher = self.create_publisher(
            ObjectCountArray, counts_topic, 10
        )
        self.markers_publisher = self.create_publisher(
            MarkerArray, markers_topic, 10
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
            f"frame '{self.map_frame}'."
        )

    def _set_targets(self, request, response):
        targets = [normalize_class_name(name) for name in request.target_classes]
        targets = list(dict.fromkeys(name for name in targets if name))
        if len(targets) != 3:
            response.accepted = False
            response.message = "Exactly three distinct non-empty classes are required."
            return response

        self.target_classes = targets
        self._clear_tracks()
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
        for detected in message.objects:
            class_name = normalize_class_name(detected.class_name)
            if self.target_classes and class_name not in self.target_classes:
                continue
            if detected.confidence < self.minimum_confidence:
                continue

            position = (
                detected.pose.position.x,
                detected.pose.position.y,
                detected.pose.position.z,
            )
            known = self.tracked[class_name]

            match = None
            if detected.tracking_id:
                match = next(
                    (
                        index
                        for index, item in enumerate(known)
                        if item["tracking_id"] == detected.tracking_id
                    ),
                    None,
                )
            if match is None:
                match = nearest_index(
                    [item["position"] for item in known],
                    position,
                    self.deduplication_distance,
                )

            if match is None:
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
                        "marker_id": self.next_marker_id,
                    }
                )
                self.next_marker_id += 1
                changed = True
            elif detected.confidence > known[match]["confidence"]:
                # Keep the most confident location instead of creating an FP.
                known[match]["position"] = position
                known[match]["confidence"] = float(detected.confidence)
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
            count.count = len(self.tracked[class_name])
            counts.counts.append(count)
        self.counts_publisher.publish(counts)

        markers = MarkerArray()
        for class_name in ordered_classes:
            for tracked in self.tracked[class_name]:
                markers.markers.extend(
                    self._make_markers(class_name, tracked, now)
                )
        self.markers_publisher.publish(markers)

        if ordered_classes:
            printable = ", ".join(
                f"{name}: {len(self.tracked[name])}" for name in ordered_classes
            )
            self.get_logger().info(f"RESULT {printable}")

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
        label.text = (
            f"{class_name} ({tracked['confidence']:.2f})"
        )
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
