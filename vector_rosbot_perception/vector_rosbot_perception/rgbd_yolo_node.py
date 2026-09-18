"""CPU-friendly RGB-D YOLO node that publishes only time-correct 3D detections."""

import threading
import time
from typing import Any

import cv2
from cv_bridge import CvBridge
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import SetBool
from tf2_geometry_msgs import do_transform_point
from tf2_ros import (
    Buffer,
    ConnectivityException,
    ExtrapolationException,
    LookupException,
    TransformListener,
)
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
from .detection_filters import bbox_geometry_rejection_reason, height_rejection_reason
from .detector_backend import Detection2D, YoloDetectorBackend
from .tabletop_filters import (
    combined_support_rejection_reason,
    depth_bimodality_rejection_reason,
    distance_relaxed_minimum,
    occlusion_step_rejection_reason,
    support_ring_point_cloud,
    target_up_in_source_frame,
    validate_tabletop_candidate,
)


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
        self.filter_relaxation_start_depth = float(
            self.get_parameter("filter_relaxation_start_depth").value
        )
        self.filter_relaxation_full_depth = float(
            self.get_parameter("filter_relaxation_full_depth").value
        )
        self.far_minimum_surface_clearance = float(
            self.get_parameter("far_minimum_surface_clearance").value
        )
        self.far_table_plane_minimum_inlier_ratio = float(
            self.get_parameter("far_table_plane_minimum_inlier_ratio").value
        )
        self.support_ring_scale = float(self.get_parameter("support_ring_scale").value)
        self.minimum_support_pixels = int(self.get_parameter("minimum_support_pixels").value)
        self.support_minimum_depth = float(
            self.get_parameter("support_minimum_depth").value
        )
        self.support_maximum_depth = float(
            self.get_parameter("support_maximum_depth").value
        )
        self.depth_bimodality_filter_enabled = bool(
            self.get_parameter("depth_bimodality_filter_enabled").value
        )
        self.bimodality_ring_scale = float(
            self.get_parameter("bimodality_ring_scale").value
        )
        self.bimodality_minimum_pixels = int(
            self.get_parameter("bimodality_minimum_pixels").value
        )
        self.bimodality_minimum_separation = float(
            self.get_parameter("bimodality_minimum_separation").value
        )
        self.bimodality_minimum_cluster_fraction = float(
            self.get_parameter("bimodality_minimum_cluster_fraction").value
        )
        self.bimodality_hull_margin = float(
            self.get_parameter("bimodality_hull_margin").value
        )
        self.table_plane_filter_enabled = bool(
            self.get_parameter("table_plane_filter_enabled").value
        )
        self.table_plane_ring_scale = float(
            self.get_parameter("table_plane_ring_scale").value
        )
        self.table_plane_sample_step = int(
            self.get_parameter("table_plane_sample_step").value
        )
        self.table_plane_distance_threshold = float(
            self.get_parameter("table_plane_distance_threshold").value
        )
        self.table_plane_maximum_tilt_degrees = float(
            self.get_parameter("table_plane_maximum_tilt_degrees").value
        )
        self.table_plane_minimum_inliers = int(
            self.get_parameter("table_plane_minimum_inliers").value
        )
        self.table_plane_minimum_inlier_ratio = float(
            self.get_parameter("table_plane_minimum_inlier_ratio").value
        )
        self.minimum_height_above_table = float(
            self.get_parameter("minimum_height_above_table").value
        )
        self.maximum_height_above_table = float(
            self.get_parameter("maximum_height_above_table").value
        )
        self.occlusion_step_filter_enabled = bool(
            self.get_parameter("occlusion_step_filter_enabled").value
        )
        self.minimum_occlusion_step = float(
            self.get_parameter("minimum_occlusion_step").value
        )
        self.table_hull_minimum_area = float(
            self.get_parameter("table_hull_minimum_area").value
        )
        self.table_hull_margin = float(
            self.get_parameter("table_hull_margin").value
        )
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
        self.object_height_filter_enabled = bool(
            self.get_parameter("object_height_filter_enabled").value
        )
        self.minimum_object_height = float(
            self.get_parameter("minimum_object_height").value
        )
        self.maximum_object_height = float(
            self.get_parameter("maximum_object_height").value
        )
        self.inference_period = 1.0 / max(0.01, float(self.get_parameter("inference_rate").value))
        self._enabled = threading.Event()
        if bool(self.get_parameter("enabled_on_start").value):
            self._enabled.set()
        self._sequence = 0
        self._latest_lock = threading.Lock()
        self._latest: tuple[Image, Image, CameraInfo] | None = None
        self._latest_rgb: Image | None = None
        self._latest_depth: Image | None = None
        self._latest_info: CameraInfo | None = None
        self._new_frame = threading.Event()
        self._stop_worker = threading.Event()
        self._first_frame_logged = False
        self._first_inference_logged = False
        self._input_counts = {"rgb": 0, "depth": 0, "info": 0}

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
        self.enable_service = self.create_service(
            SetBool,
            str(self.get_parameter("enable_service").value),
            self._set_enabled,
        )

        self.sync_slop = max(0.0, float(self.get_parameter("sync_slop").value))
        # The Gazebo bridge and depth registration publish RELIABLE. Matching
        # that policy avoids large RGB/depth samples being silently starved by
        # the default Fast DDS setup on this workstation.
        self._camera_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        # Each high-rate input gets its own callback group. Large image
        # deserialisation must not be starved by the much smaller CameraInfo
        # stream. Subscriptions exist only while the camera gate is open.
        self._rgb_callback_group = MutuallyExclusiveCallbackGroup()
        self._depth_callback_group = MutuallyExclusiveCallbackGroup()
        self._info_callback_group = MutuallyExclusiveCallbackGroup()
        self.rgb_sub = None
        self.depth_sub = None
        self.info_sub = None
        if self._enabled.is_set():
            self._start_camera_subscriptions()
        self._worker = threading.Thread(
            target=self._run_worker,
            name="rgbd_yolo_worker",
            daemon=True,
        )
        self._worker.start()
        self._health_timer = self.create_timer(5.0, self._report_input_health)
        height_text = (
            f"{self.minimum_object_height:.2f}-{self.maximum_object_height:.2f} m"
            if self.object_height_filter_enabled
            else "off"
        )
        self.get_logger().info(
            f"RGB-D YOLO ready: target={self.target_frame}, "
            f"range={self.minimum_depth:.2f}-{self.maximum_depth:.2f} m, "
            f"height={height_text}, "
            f"rate<={1.0 / self.inference_period:.1f} Hz, "
            f"camera={'on' if self._enabled.is_set() else 'off'}"
        )

    def _declare_parameters(self) -> None:
        self.declare_parameter("model_path", "")
        self.declare_parameter("device", "cpu")
        self.declare_parameter("image_size", 512)
        # Matches config/yolo_tf_debug.yaml and the counter acceptance threshold.
        self.declare_parameter("confidence_threshold", 0.80)
        self.declare_parameter("target_classes", ["apple", "banana", "bowl"])
        self.declare_parameter("rgb_topic", "/overhead_camera/color/image_raw")
        self.declare_parameter(
            "aligned_depth_topic",
            "/overhead_camera/aligned_depth_to_color/image_raw",
        )
        self.declare_parameter("camera_info_topic", "/overhead_camera/color/camera_info")
        self.declare_parameter("output_topic", "/vector/perception/detections_3d")
        self.declare_parameter("debug_image_topic", "/vector/perception/debug_image")
        self.declare_parameter("debug_marker_topic", "/vector/perception/debug_markers")
        self.declare_parameter("target_frame", "base_link")
        self.declare_parameter("minimum_depth", 0.28)
        self.declare_parameter("maximum_depth", 5.0)
        self.declare_parameter("roi_scale", 0.50)
        self.declare_parameter("surface_filter_enabled", True)
        self.declare_parameter("minimum_surface_clearance", 0.020)
        self.declare_parameter("filter_relaxation_start_depth", 1.10)
        self.declare_parameter("filter_relaxation_full_depth", 1.50)
        self.declare_parameter("far_minimum_surface_clearance", 0.005)
        self.declare_parameter("far_table_plane_minimum_inlier_ratio", 0.30)
        self.declare_parameter("support_ring_scale", 1.35)
        self.declare_parameter("minimum_support_pixels", 50)
        self.declare_parameter("support_minimum_depth", 0.20)
        self.declare_parameter("support_maximum_depth", 3.00)
        self.declare_parameter("depth_bimodality_filter_enabled", True)
        self.declare_parameter("bimodality_ring_scale", 1.80)
        self.declare_parameter("bimodality_minimum_pixels", 80)
        self.declare_parameter("bimodality_minimum_separation", 0.10)
        self.declare_parameter("bimodality_minimum_cluster_fraction", 0.20)
        self.declare_parameter("bimodality_hull_margin", 0.020)
        self.declare_parameter("table_plane_filter_enabled", True)
        self.declare_parameter("table_plane_ring_scale", 2.00)
        self.declare_parameter("table_plane_sample_step", 2)
        self.declare_parameter("table_plane_distance_threshold", 0.015)
        self.declare_parameter("table_plane_maximum_tilt_degrees", 20.0)
        self.declare_parameter("table_plane_minimum_inliers", 50)
        self.declare_parameter("table_plane_minimum_inlier_ratio", 0.45)
        self.declare_parameter("minimum_height_above_table", 0.015)
        self.declare_parameter("maximum_height_above_table", 0.65)
        # A detection that really stands on the scanned table must have that
        # table (or its own base) directly below its contact point. An object
        # on a table *behind* the scanned one pokes out above the scanned
        # table's far edge, so the rows underneath show the much nearer table.
        self.declare_parameter("occlusion_step_filter_enabled", True)
        self.declare_parameter("minimum_occlusion_step", 0.35)
        self.declare_parameter("table_hull_minimum_area", 0.002)
        self.declare_parameter("table_hull_margin", 0.005)
        self.declare_parameter("geometry_filter_enabled", True)
        self.declare_parameter("maximum_box_area_ratio", 0.08)
        self.declare_parameter("maximum_box_width_ratio", 0.45)
        self.declare_parameter("maximum_box_height_ratio", 0.65)
        self.declare_parameter("object_height_filter_enabled", True)
        self.declare_parameter("minimum_object_height", 0.70)
        self.declare_parameter("maximum_object_height", 1.50)
        self.declare_parameter("sync_slop", 0.08)
        self.declare_parameter("inference_rate", 2.0)
        self.declare_parameter("enabled_on_start", False)
        self.declare_parameter("enable_service", "/vector/perception/set_enabled")

    def _set_enabled(self, request: SetBool.Request, response: SetBool.Response):
        """Gate image intake and inference; disabled is the safe/default state."""
        requested = bool(request.data)
        already_requested = self._enabled.is_set() == requested
        if requested:
            self._enabled.set()
            if not already_requested:
                self._start_camera_subscriptions()
        else:
            self._enabled.clear()
            if not already_requested:
                self._stop_camera_subscriptions()
            with self._latest_lock:
                self._latest = None
                self._latest_rgb = None
                self._latest_depth = None
                self._latest_info = None
                self._new_frame.clear()
            delete_all = Marker()
            delete_all.action = Marker.DELETEALL
            self.marker_publisher.publish(MarkerArray(markers=[delete_all]))

        response.success = True
        state = "on" if requested else "off"
        response.message = f"Camera recognition is {state}."
        if not already_requested:
            self.get_logger().info(response.message)
        return response

    def _start_camera_subscriptions(self) -> None:
        """Subscribe lazily so the disabled state consumes no camera stream."""
        self._first_frame_logged = False
        self._first_inference_logged = False
        self._input_counts = {"rgb": 0, "depth": 0, "info": 0}
        self.rgb_sub = self.create_subscription(
            Image,
            str(self.get_parameter("rgb_topic").value),
            self._on_rgb,
            self._camera_qos,
            callback_group=self._rgb_callback_group,
        )
        self.depth_sub = self.create_subscription(
            Image,
            str(self.get_parameter("aligned_depth_topic").value),
            self._on_depth,
            self._camera_qos,
            callback_group=self._depth_callback_group,
        )
        self.info_sub = self.create_subscription(
            CameraInfo,
            str(self.get_parameter("camera_info_topic").value),
            self._on_info,
            self._camera_qos,
            callback_group=self._info_callback_group,
        )

    def _stop_camera_subscriptions(self) -> None:
        """Release camera subscriptions when recognition is disabled."""
        for attribute in ("rgb_sub", "depth_sub", "info_sub"):
            subscription = getattr(self, attribute)
            if subscription is not None:
                self.destroy_subscription(subscription)
                setattr(self, attribute, None)

    @staticmethod
    def _stamp_seconds(message) -> float:
        return float(message.header.stamp.sec) + float(message.header.stamp.nanosec) / 1e9

    def _on_depth(self, depth: Image) -> None:
        self._input_counts["depth"] += 1
        if self._enabled.is_set():
            with self._latest_lock:
                self._latest_depth = depth
                self._try_pair_locked()

    def _on_info(self, info: CameraInfo) -> None:
        self._input_counts["info"] += 1
        if self._enabled.is_set():
            with self._latest_lock:
                self._latest_info = info
                self._try_pair_locked()

    def _on_rgb(self, rgb: Image) -> None:
        """Cache RGB and hand the newest time-aligned set to the worker."""
        self._input_counts["rgb"] += 1
        if not self._enabled.is_set():
            return
        with self._latest_lock:
            self._latest_rgb = rgb
            self._try_pair_locked()

    def _try_pair_locked(self) -> None:
        """Pair caches by sensor timestamp; caller holds ``_latest_lock``."""
        rgb = self._latest_rgb
        depth = self._latest_depth
        info = self._latest_info
        if rgb is None or depth is None or info is None:
            return
        rgb_stamp = self._stamp_seconds(rgb)
        if (
            abs(rgb_stamp - self._stamp_seconds(depth)) > self.sync_slop
            or abs(rgb_stamp - self._stamp_seconds(info)) > self.sync_slop
        ):
            return
        if not self._first_frame_logged:
            self._first_frame_logged = True
            self.get_logger().info("Received the first enabled RGB-D frame.")
        self._latest = (rgb, depth, info)
        self._new_frame.set()

    def _report_input_health(self) -> None:
        if self._enabled.is_set() and not self._first_frame_logged:
            self.get_logger().warning(
                "Camera gate is on but no RGB-D set has paired yet; received "
                f"rgb={self._input_counts['rgb']}, depth={self._input_counts['depth']}, "
                f"info={self._input_counts['info']}."
            )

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
            if frame is None or not self._enabled.is_set():
                continue
            try:
                inference_started = time.monotonic()
                self._process_frame(*frame)
                if not self._first_inference_logged:
                    self._first_inference_logged = True
                    elapsed = time.monotonic() - inference_started
                    self.get_logger().info(
                        f"First enabled RGB-D inference completed in {elapsed:.2f} s."
                    )
            # Keep one bad image or model result from killing the worker.
            except Exception as error:
                self.get_logger().error(f"RGB-D YOLO worker dropped frame: {error}")
            last_inference = time.monotonic()

    def _process_frame(self, rgb_msg: Image, depth_msg: Image, info_msg: CameraInfo) -> None:
        if not self._enabled.is_set():
            return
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
            self.get_logger().warning(
                "RGB image has no frame_id; dropping frame.",
                throttle_duration_sec=5.0,
            )
            return
        try:
            fx, fy, cx, cy = intrinsics_from_camera_info(info_msg.k, info_msg.p)
        except ValueError as error:
            self.get_logger().warning(str(error), throttle_duration_sec=5.0)
            return

        detections = self.detector.infer(bgr_image)
        # Disabling during a long inference must not leak a late detection into
        # the next navigation leg.
        if not self._enabled.is_set():
            return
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
            effective_minimum_clearance = distance_relaxed_minimum(
                depth,
                self.filter_relaxation_start_depth,
                self.filter_relaxation_full_depth,
                self.minimum_surface_clearance,
                self.far_minimum_surface_clearance,
            )
            effective_minimum_plane_ratio = distance_relaxed_minimum(
                depth,
                self.filter_relaxation_start_depth,
                self.filter_relaxation_full_depth,
                self.table_plane_minimum_inlier_ratio,
                self.far_table_plane_minimum_inlier_ratio,
            )
            distance_relaxed = (
                effective_minimum_clearance < self.minimum_surface_clearance
                or effective_minimum_plane_ratio
                < self.table_plane_minimum_inlier_ratio
            )
            bimodality_reason = None
            if self.depth_bimodality_filter_enabled:
                bimodality_reason = depth_bimodality_rejection_reason(
                    depth_image,
                    depth_msg.encoding,
                    bounds,
                    self.support_minimum_depth,
                    self.support_maximum_depth,
                    self.bimodality_ring_scale,
                    self.bimodality_minimum_pixels,
                    self.bimodality_minimum_separation,
                    self.bimodality_minimum_cluster_fraction,
                )
                # A bimodal ring marks a candidate as crossing a depth edge.
                # When plane validation is available, let its tabletop hull
                # decide so a real object close to an edge is not discarded
                # solely because background is visible outside the table.
                if (
                    bimodality_reason is not None
                    and not self.table_plane_filter_enabled
                ):
                    self._draw_detection(
                        debug_image,
                        detection,
                        f"depth-edge rejected; {bimodality_reason}",
                        (0, 165, 255),
                    )
                    continue
            clearance = None
            if self.surface_filter_enabled:
                # The support ring must look past the scanned tabletop (the
                # surface right behind the object and the room behind the table
                # edge), so it uses its own window instead of the detection
                # window. The raw clearance is only a risk hint when the more
                # reliable table-plane/hull validation is enabled.
                clearance = surface_clearance_for_bbox(
                    depth_image,
                    depth_msg.encoding,
                    bounds,
                    depth,
                    self.support_minimum_depth,
                    self.support_maximum_depth,
                    self.support_ring_scale,
                    self.minimum_support_pixels,
                )
                if not self.table_plane_filter_enabled:
                    surface_reason = combined_support_rejection_reason(
                        clearance,
                        effective_minimum_clearance,
                        False,
                    )
                    if surface_reason is not None:
                        self._draw_detection(
                            debug_image,
                            detection,
                            f"surface rejected; {surface_reason}",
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
                    self.target_frame,
                    rgb_msg.header.frame_id.lstrip("/"),
                    rgb_msg.header.stamp,
                )
                transformed = do_transform_point(point, transform)
            except (LookupException, ConnectivityException, ExtrapolationException) as error:
                self.get_logger().warning(
                    f"TF {rgb_msg.header.frame_id} -> {self.target_frame} "
                    f"unavailable at image stamp: {error}",
                    throttle_duration_sec=5.0,
                )
                self._draw_detection(
                    debug_image,
                    detection,
                    f"TF failed; z={depth:.2f}m",
                    (0, 165, 255),
                )
                continue
            except ValueError as error:
                self._draw_detection(debug_image, detection, str(error), (0, 0, 255))
                continue

            plane_height = None
            if self.table_plane_filter_enabled:
                support_points = support_ring_point_cloud(
                    depth_image,
                    depth_msg.encoding,
                    bounds,
                    self.support_minimum_depth,
                    self.support_maximum_depth,
                    self.table_plane_ring_scale,
                    self.table_plane_sample_step,
                    fx,
                    fy,
                    cx,
                    cy,
                )
                rotation = transform.transform.rotation
                try:
                    expected_up = target_up_in_source_frame(
                        (rotation.x, rotation.y, rotation.z, rotation.w)
                    )
                except ValueError as error:
                    self._draw_detection(
                        debug_image,
                        detection,
                        f"table rejected; {error}",
                        (0, 165, 255),
                    )
                    continue
                hull_margin = self.table_hull_margin
                if bimodality_reason is not None:
                    hull_margin = max(hull_margin, self.bimodality_hull_margin)
                table_result = validate_tabletop_candidate(
                    support_points,
                    (x, y, z),
                    expected_up,
                    self.table_plane_distance_threshold,
                    self.table_plane_maximum_tilt_degrees,
                    self.table_plane_minimum_inliers,
                    effective_minimum_plane_ratio,
                    self.minimum_height_above_table,
                    self.maximum_height_above_table,
                    self.table_hull_minimum_area,
                    hull_margin,
                )
                support_reason = combined_support_rejection_reason(
                    clearance,
                    effective_minimum_clearance,
                    True,
                    table_result,
                )
                if support_reason is not None:
                    edge_text = ""
                    if bimodality_reason is not None:
                        edge_text = f"depth edge {bimodality_reason}; "
                    if distance_relaxed:
                        edge_text += (
                            f"far thresholds clearance>="
                            f"{effective_minimum_clearance:.3f}m, plane ratio>="
                            f"{effective_minimum_plane_ratio:.2f}; "
                        )
                    self._draw_detection(
                        debug_image,
                        detection,
                        f"table rejected; {edge_text}{support_reason}",
                        (0, 165, 255),
                    )
                    continue
                plane_height = table_result.object_height

            # Scene-consistency gate: the local ring and plane checks only prove
            # that the candidate stands on *some* horizontal surface of about
            # the right height. A box on the next table, seen over the scanned
            # table's far edge, satisfies all of them. Such a detection is
            # occluded - the rows directly below its contact point show the
            # much nearer scanned table - while a real object on the scanned
            # table always has that table below its base.
            if self.occlusion_step_filter_enabled:
                occlusion_reason = occlusion_step_rejection_reason(
                    depth_image,
                    depth_msg.encoding,
                    bounds,
                    depth,
                    self.minimum_occlusion_step,
                )
                if occlusion_reason is not None:
                    self._draw_detection(
                        debug_image,
                        detection,
                        f"occluded rejected; {occlusion_reason}",
                        (0, 165, 255),
                    )
                    continue

            # Real-coordinate gate: an object that only ever appears on a
            # tabletop cannot sit under the table. Table legs and the gap
            # between them survive the 2D, depth and support-ring checks, so
            # reject them here with the transformed height.
            if self.object_height_filter_enabled:
                height_reason = height_rejection_reason(
                    transformed.point.z,
                    self.minimum_object_height,
                    self.maximum_object_height,
                )
                if height_reason is not None:
                    self._draw_detection(
                        debug_image,
                        detection,
                        f"height rejected; {height_reason}",
                        (0, 165, 255),
                    )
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
                if clearance < effective_minimum_clearance:
                    clearance_text += " plane-pass"
            plane_text = ""
            if plane_height is not None:
                plane_text = f" table_h={plane_height:.3f}m"
            if bimodality_reason is not None:
                plane_text += " edge-checked"
            if distance_relaxed:
                plane_text += (
                    f" far-pass(c={effective_minimum_clearance:.3f},"
                    f"p={effective_minimum_plane_ratio:.2f})"
                )
            self._draw_detection(
                debug_image,
                detection,
                f"z={depth:.2f}m{clearance_text}{plane_text} "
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
    def _draw_detection(
        image: Any,
        detection: Detection2D,
        suffix: str,
        color: tuple[int, int, int],
    ) -> None:
        start = (max(0, int(detection.xmin)), max(0, int(detection.ymin)))
        end = (max(0, int(detection.xmax)), max(0, int(detection.ymax)))
        cv2.rectangle(image, start, end, color, 2)
        text = f"{detection.class_name} {detection.confidence:.2f} {suffix}"
        cv2.putText(
            image,
            text,
            (start[0], max(16, start[1] - 6)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.42,
            color,
            1,
            cv2.LINE_AA,
        )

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
        self._enabled.clear()
        self._stop_camera_subscriptions()
        self._stop_worker.set()
        self._new_frame.set()
        if hasattr(self, "_worker") and self._worker.is_alive():
            self._worker.join(timeout=2.0)
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    executor = MultiThreadedExecutor(num_threads=4)
    try:
        node = RgbdYoloNode()
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            executor.remove_node(node)
            node.destroy_node()
        executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()
