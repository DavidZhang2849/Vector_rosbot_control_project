"""CPU-friendly RGB-D YOLO node that publishes only time-correct 3D detections."""

import threading
import time
from typing import Any

import cv2
from cv_bridge import CvBridge
import message_filters
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, ConnectivityException, ExtrapolationException, LookupException, TransformListener
from vector_rosbot_interfaces.msg import DetectedObject, DetectedObjectArray
from visualization_msgs.msg import Marker, MarkerArray

from .depth_utils import (
    backproject_pixel,
    clamp_bbox,
    intrinsics_from_camera_info,
    median_depth_for_bbox,
    surface_clearance_for_bbox,
    validate_aligned_dimensions,
)
from .detection_filters import bbox_geometry_rejection_reason
from .detector_backend import Detection2D, YoloDetectorBackend


class RgbdYoloNode(Node):
    """Synchronise frames, keep only the newest one, then infer on a worker thread."""

    def __init__(self) -> None:
        super().__init__("rgbd_yolo_node")
        self._declare_parameters()
        self.bridge = CvBridge()
        self.target_frame = str(self.get_parameter("target_frame").value).lstrip("/")
        self.minimum_depth = float(self.get_parameter("minimum_depth").value)
        self.maximum_depth = float(self.get_parameter("maximum_depth").value)
        self.roi_scale = float(self.get_parameter("roi_scale").value)
        self.surface_filter_enabled = bool(self.get_parameter("surface_filter_enabled").value)
        self.minimum_surface_clearance = float(
            self.get_parameter("minimum_surface_clearance").value
        )
        self.support_ring_scale = float(self.get_parameter("support_ring_scale").value)
        self.minimum_support_pixels = int(self.get_parameter("minimum_support_pixels").value)
        self.geometry_filter_enabled = bool(self.get_parameter("geometry_filter_enabled").value)
        self.maximum_box_area_ratio = float(
            self.get_parameter("maximum_box_area_ratio").value
        )
        self.maximum_box_width_ratio = float(
            self.get_parameter("maximum_box_width_ratio").value
        )
        self.maximum_box_height_ratio = float(
            self.get_parameter("maximum_box_height_ratio").value
        )
        self.inference_period = 1.0 / max(0.01, float(self.get_parameter("inference_rate").value))
        self._sequence = 0
        self._latest_lock = threading.Lock()
        self._latest: tuple[Image, Image, CameraInfo] | None = None
        self._new_frame = threading.Event()
        self._stop_worker = threading.Event()

        self.detector = YoloDetectorBackend(
            model_path=str(self.get_parameter("model_path").value),
            device=str(self.get_parameter("device").value),
            image_size=int(self.get_parameter("image_size").value),
            confidence_threshold=float(self.get_parameter("confidence_threshold").value),
            target_classes=list(self.get_parameter("target_classes").value),
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.detections_publisher = self.create_publisher(
            DetectedObjectArray, str(self.get_parameter("output_topic").value), 10
        )
        self.debug_publisher = self.create_publisher(
            Image, str(self.get_parameter("debug_image_topic").value), 10
        )
        self.marker_publisher = self.create_publisher(
            MarkerArray, str(self.get_parameter("debug_marker_topic").value), 10
        )

        sync_queue_size = int(self.get_parameter("sync_queue_size").value)
        sync_slop = float(self.get_parameter("sync_slop").value)
        self.rgb_sub = message_filters.Subscriber(
            self, Image, str(self.get_parameter("rgb_topic").value), qos_profile_sensor_data
        )
        self.depth_sub = message_filters.Subscriber(
            self, Image, str(self.get_parameter("aligned_depth_topic").value), qos_profile_sensor_data
        )
        self.info_sub = message_filters.Subscriber(
            self, CameraInfo, str(self.get_parameter("camera_info_topic").value), qos_profile_sensor_data
        )
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.rgb_sub, self.depth_sub, self.info_sub], sync_queue_size, sync_slop
        )
        self.sync.registerCallback(self._on_synchronised_frame)
        self._worker = threading.Thread(target=self._run_worker, name="rgbd_yolo_worker", daemon=True)
        self._worker.start()
        self.get_logger().info(
            f"RGB-D YOLO ready: target={self.target_frame}, rate<={1.0 / self.inference_period:.1f} Hz"
        )

    def _declare_parameters(self) -> None:
        self.declare_parameter("model_path", "")
        self.declare_parameter("device", "cpu")
        self.declare_parameter("image_size", 512)
        self.declare_parameter("confidence_threshold", 0.50)
        self.declare_parameter("target_classes", ["apple", "banana", "bowl"])
        self.declare_parameter("rgb_topic", "/overhead_camera/color/image_raw")
        self.declare_parameter("aligned_depth_topic", "/overhead_camera/aligned_depth_to_color/image_raw")
        self.declare_parameter("camera_info_topic", "/overhead_camera/color/camera_info")
        self.declare_parameter("output_topic", "/vector/perception/detections_3d")
        self.declare_parameter("debug_image_topic", "/vector/perception/debug_image")
        self.declare_parameter("debug_marker_topic", "/vector/perception/debug_markers")
        self.declare_parameter("target_frame", "base_link")
        self.declare_parameter("minimum_depth", 0.28)
        self.declare_parameter("maximum_depth", 5.0)
        self.declare_parameter("roi_scale", 0.50)
        self.declare_parameter("surface_filter_enabled", True)
        self.declare_parameter("minimum_surface_clearance", 0.015)
        self.declare_parameter("support_ring_scale", 1.35)
        self.declare_parameter("minimum_support_pixels", 50)
        self.declare_parameter("geometry_filter_enabled", True)
        self.declare_parameter("maximum_box_area_ratio", 0.08)
        self.declare_parameter("maximum_box_width_ratio", 0.45)
        self.declare_parameter("maximum_box_height_ratio", 0.65)
        self.declare_parameter("sync_queue_size", 5)
        self.declare_parameter("sync_slop", 0.08)
        self.declare_parameter("inference_rate", 2.0)

    def _on_synchronised_frame(self, rgb: Image, depth: Image, info: CameraInfo) -> None:
        """Subscription callback intentionally does no conversion or inference."""
        with self._latest_lock:
            self._latest = (rgb, depth, info)
            self._new_frame.set()

    def _run_worker(self) -> None:
        last_inference = 0.0
        while not self._stop_worker.is_set():
            self._new_frame.wait(timeout=0.1)
            if self._stop_worker.is_set() or not self._new_frame.is_set():
                continue
            remaining = self.inference_period - (time.monotonic() - last_inference)
            if remaining > 0.0 and self._stop_worker.wait(remaining):
                break
            with self._latest_lock:
                frame = self._latest
                self._latest = None
                self._new_frame.clear()
            if frame is None:
                continue
            try:
                self._process_frame(*frame)
            except Exception as error:  # Keep one bad image or model result from killing the worker.
                self.get_logger().error(f"RGB-D YOLO worker dropped frame: {error}")
            last_inference = time.monotonic()

    def _process_frame(self, rgb_msg: Image, depth_msg: Image, info_msg: CameraInfo) -> None:
        bgr_image = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding="bgr8")
        depth_image = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding="passthrough")
        if not validate_aligned_dimensions(
            bgr_image.shape, depth_image.shape, info_msg.width, info_msg.height
        ):
            self.get_logger().warning(
                "RGB, aligned depth and RGB CameraInfo dimensions differ; dropping frame.",
                throttle_duration_sec=5.0,
            )
            return
        if not rgb_msg.header.frame_id:
            self.get_logger().warning("RGB image has no frame_id; dropping frame.", throttle_duration_sec=5.0)
            return
        try:
            fx, fy, cx, cy = intrinsics_from_camera_info(info_msg.k, info_msg.p)
        except ValueError as error:
            self.get_logger().warning(str(error), throttle_duration_sec=5.0)
            return

        detections = self.detector.infer(bgr_image)
        debug_image = bgr_image.copy()
        output = DetectedObjectArray()
        output.header.frame_id = self.target_frame
        output.header.stamp = rgb_msg.header.stamp
        markers = MarkerArray()
        delete_all = Marker()
        delete_all.action = Marker.DELETEALL
        markers.markers.append(delete_all)

        for index, detection in enumerate(detections):
            bounds = clamp_bbox(
                detection.xmin,
                detection.ymin,
                detection.xmax,
                detection.ymax,
                bgr_image.shape[1],
                bgr_image.shape[0],
            )
            if bounds is None:
                self._draw_detection(debug_image, detection, "invalid image bounds", (0, 0, 255))
                continue
            if self.geometry_filter_enabled:
                rejection_reason = bbox_geometry_rejection_reason(
                    bounds,
                    bgr_image.shape[1],
                    bgr_image.shape[0],
                    self.maximum_box_area_ratio,
                    self.maximum_box_width_ratio,
                    self.maximum_box_height_ratio,
                )
                if rejection_reason is not None:
                    self._draw_detection(
                        debug_image,
                        detection,
                        f"geometry rejected; {rejection_reason}",
                        (0, 165, 255),
                    )
                    continue
            depth = median_depth_for_bbox(
                depth_image,
                depth_msg.encoding,
                bounds,
                self.minimum_depth,
                self.maximum_depth,
                self.roi_scale,
            )
            if depth is None:
                self._draw_detection(debug_image, detection, "no valid depth", (0, 0, 255))
                continue
            clearance = None
            if self.surface_filter_enabled:
                clearance = surface_clearance_for_bbox(
                    depth_image,
                    depth_msg.encoding,
                    bounds,
                    depth,
                    self.minimum_depth,
                    self.maximum_depth,
                    self.support_ring_scale,
                    self.minimum_support_pixels,
                )
                if (
                    clearance is not None
                    and clearance < self.minimum_surface_clearance
                ):
                    self._draw_detection(
                        debug_image,
                        detection,
                        f"surface rejected; clearance={clearance:.3f}m",
                        (0, 165, 255),
                    )
                    continue
            u = (bounds[0] + bounds[2]) / 2.0
            v = (bounds[1] + bounds[3]) / 2.0
            try:
                x, y, z = backproject_pixel(u, v, depth, fx, fy, cx, cy)
                point = PointStamped()
                point.header = rgb_msg.header
                point.point.x, point.point.y, point.point.z = x, y, z
                transform = self.tf_buffer.lookup_transform(
                    self.target_frame, rgb_msg.header.frame_id.lstrip("/"), rgb_msg.header.stamp
                )
                transformed = do_transform_point(point, transform)
            except (LookupException, ConnectivityException, ExtrapolationException) as error:
                self.get_logger().warning(
                    f"TF {rgb_msg.header.frame_id} -> {self.target_frame} unavailable at image stamp: {error}",
                    throttle_duration_sec=5.0,
                )
                self._draw_detection(debug_image, detection, f"TF failed; z={depth:.2f}m", (0, 165, 255))
                continue
            except ValueError as error:
                self._draw_detection(debug_image, detection, str(error), (0, 0, 255))
                continue

            self._sequence += 1
            detected = DetectedObject()
            detected.tracking_id = f"{detection.class_name}_{self._sequence}"
            detected.class_name = detection.class_name
            detected.confidence = detection.confidence
            detected.pose.position.x = transformed.point.x
            detected.pose.position.y = transformed.point.y
            detected.pose.position.z = transformed.point.z
            detected.pose.orientation.w = 1.0
            # TODO: infer physical object size from a depth mask/point cloud.
            detected.size.x = 0.0
            detected.size.y = 0.0
            detected.size.z = 0.0
            output.objects.append(detected)
            markers.markers.extend(self._make_markers(detected, rgb_msg.header.stamp, index))
            clearance_text = ""
            if clearance is not None:
                clearance_text = f" clearance={clearance:.3f}m"
            self._draw_detection(
                debug_image,
                detection,
                f"z={depth:.2f}m{clearance_text} "
                f"{self.target_frame}=({transformed.point.x:.2f}, "
                f"{transformed.point.y:.2f}, {transformed.point.z:.2f})",
                (0, 220, 0),
            )

        self.detections_publisher.publish(output)
        self.marker_publisher.publish(markers)
        debug_msg = self.bridge.cv2_to_imgmsg(debug_image, encoding="bgr8")
        debug_msg.header = rgb_msg.header
        self.debug_publisher.publish(debug_msg)

    @staticmethod
    def _draw_detection(image: Any, detection: Detection2D, suffix: str, color: tuple[int, int, int]) -> None:
        start = (max(0, int(detection.xmin)), max(0, int(detection.ymin)))
        end = (max(0, int(detection.xmax)), max(0, int(detection.ymax)))
        cv2.rectangle(image, start, end, color, 2)
        text = f"{detection.class_name} {detection.confidence:.2f} {suffix}"
        cv2.putText(image, text, (start[0], max(16, start[1] - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.42, color, 1, cv2.LINE_AA)

    def _make_markers(self, detected: DetectedObject, stamp: Any, index: int) -> list[Marker]:
        base_id = index * 2
        sphere = Marker()
        sphere.header.frame_id = self.target_frame
        sphere.header.stamp = stamp
        sphere.ns = "rgbd_yolo"
        sphere.id = base_id
        sphere.type = Marker.SPHERE
        sphere.action = Marker.ADD
        sphere.pose = detected.pose
        sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.06
        sphere.color.r, sphere.color.g, sphere.color.b, sphere.color.a = 0.1, 0.9, 0.2, 0.9

        label = Marker()
        label.header = sphere.header
        label.ns = sphere.ns
        label.id = base_id + 1
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose = detected.pose
        label.pose.position.z += 0.08
        label.pose.orientation.w = 1.0
        label.scale.z = 0.05
        label.color.r = label.color.g = label.color.b = label.color.a = 1.0
        label.text = f"{detected.class_name} {detected.confidence:.2f}"
        return [sphere, label]

    def destroy_node(self) -> bool:
        self._stop_worker.set()
        self._new_frame.set()
        if hasattr(self, "_worker") and self._worker.is_alive():
            self._worker.join(timeout=2.0)
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = RgbdYoloNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
