"""Publish a realistic /scan by raycasting the saved occupancy map.

Gazebo's gpu_lidar does not produce real reflections on the RTX 50xx GPUs used
in this workspace, so AMCL never gets usable walls to localise against.  This
node replaces that broken source: in simulation it reads the robot's Gazebo
ground-truth pose and casts rays through the offline occupancy grid.  Using
ground truth is important here: deriving the scan from AMCL's own
``map -> laser`` transform would create a feedback loop in which the scan
always agrees with the current estimate and therefore cannot correct drift.
"""

import math
from pathlib import Path

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from PIL import Image
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener


class MapLidar(Node):
    def __init__(self) -> None:
        super().__init__("map_lidar")
        self.declare_parameter("map_file", "")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("frame_id", "laser")
        self.declare_parameter("base_frame_id", "base_link")
        self.declare_parameter("ground_truth_topic", "/gazebo/dynamic_pose")
        self.declare_parameter("model_name", "rosbot")
        self.declare_parameter("world_origin_x", -1.0)
        self.declare_parameter("world_origin_y", -2.0)
        self.declare_parameter("world_origin_yaw", 0.0)
        self.declare_parameter("rate", 30.0)
        self.declare_parameter("max_range", 12.0)
        self.declare_parameter("min_range", 0.05)
        self.declare_parameter("samples", 360)

        map_file = str(self.get_parameter("map_file").value)
        self._load_map(map_file)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.frame_id = str(self.get_parameter("frame_id").value)
        self.base_frame_id = str(self.get_parameter("base_frame_id").value)
        self.model_name = str(self.get_parameter("model_name").value)
        self.world_origin_x = float(self.get_parameter("world_origin_x").value)
        self.world_origin_y = float(self.get_parameter("world_origin_y").value)
        self.world_origin_yaw = float(
            self.get_parameter("world_origin_yaw").value
        )
        self.rate = max(1.0, float(self.get_parameter("rate").value))
        # Keep the pose and its Gazebo acquisition timestamp together.  A scan
        # stamped after raycasting would pair an older pose with newer odometry
        # in AMCL, producing a systematic yaw error while the robot turns.
        self._ground_truth_sample = None
        self._last_scan_stamp_ns = None
        self._reported_ground_truth = False
        self.ground_truth_subscription = self.create_subscription(
            TFMessage,
            str(self.get_parameter("ground_truth_topic").value),
            self._on_ground_truth,
            10,
        )

        profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.publisher = self.create_publisher(
            LaserScan, str(self.get_parameter("scan_topic").value), profile
        )
        self.timer = self.create_timer(1.0 / self.rate, self._tick)

        self.max_range = float(self.get_parameter("max_range").value)
        self.min_range = float(self.get_parameter("min_range").value)
        self.samples = int(self.get_parameter("samples").value)

    @staticmethod
    def _yaw(rotation) -> float:
        return math.atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z),
        )

    @staticmethod
    def _normalize_angle(angle: float) -> float:
        return math.atan2(math.sin(angle), math.cos(angle))

    def _on_ground_truth(self, message: TFMessage) -> None:
        for transform in message.transforms:
            entity_name = transform.child_frame_id.lstrip("/")
            if entity_name != self.model_name:
                continue

            world_x = transform.transform.translation.x
            world_y = transform.transform.translation.y
            world_yaw = self._yaw(transform.transform.rotation)

            # example_map's (0, 0) is the configured fixed Gazebo world origin.
            dx = world_x - self.world_origin_x
            dy = world_y - self.world_origin_y
            c = math.cos(self.world_origin_yaw)
            s = math.sin(self.world_origin_yaw)
            map_x = c * dx + s * dy
            map_y = -s * dx + c * dy
            map_yaw = self._normalize_angle(
                world_yaw - self.world_origin_yaw
            )
            stamp_sec = int(transform.header.stamp.sec)
            stamp_nanosec = int(transform.header.stamp.nanosec)
            if stamp_sec == 0 and stamp_nanosec == 0:
                stamp = self.get_clock().now().to_msg()
                stamp_sec = stamp.sec
                stamp_nanosec = stamp.nanosec
            self._ground_truth_sample = (
                map_x,
                map_y,
                map_yaw,
                stamp_sec,
                stamp_nanosec,
            )
            if not self._reported_ground_truth:
                self.get_logger().info(
                    f"Using Gazebo pose for model '{self.model_name}' to generate /scan: "
                    f"world=({world_x:.3f}, {world_y:.3f}, {world_yaw:.3f}) -> "
                    f"map=({map_x:.3f}, {map_y:.3f}, {map_yaw:.3f})."
                )
                self._reported_ground_truth = True
            return

    def _load_map(self, map_file: str) -> None:
        if not map_file:
            map_file = (
                str(get_package_share_directory("vector_rosbot_mapping"))
                + "/maps/example_map.yaml"
            )
        self.get_logger().info(f"Loading map: {map_file}")
        meta = yaml.safe_load(Path(map_file).read_text(encoding="utf-8"))
        image_path = Path(map_file).parent / meta["image"]
        img = np.array(Image.open(image_path).convert("L"))
        self.H, self.W = img.shape
        self.res = float(meta["resolution"])
        self.origin = np.array(meta["origin"][:2], dtype=float)
        # Occupied cells are black (intensity ~0) in a trinary map.
        self.occupied = img == 0
        self.get_logger().info(
            f"Map {self.W}x{self.H}, res={self.res}, origin={self.origin.tolist()}"
        )

    def _world_to_pixel(self, x: float, y: float):
        # Returns (col, row_bottom) for a world point in the map frame.
        col = (x - self.origin[0]) / self.res
        row_bottom = (y - self.origin[1]) / self.res
        return col, row_bottom

    def _raycast_scan(self, x, y, yaw, angle_min, increment, samples):
        """Raycast every beam together to sustain the configured scan rate."""
        angles = yaw + angle_min + (np.arange(samples) + 0.5) * increment
        cosines = np.cos(angles)
        sines = np.sin(angles)
        ranges = np.full(samples, self.max_range, dtype=np.float32)
        active = np.ones(samples, dtype=bool)
        step = self.res * 0.5
        for distance in np.arange(step, self.max_range + step, step):
            columns = np.rint(
                (x + distance * cosines - self.origin[0]) / self.res
            ).astype(np.int32)
            rows = np.rint(
                (y + distance * sines - self.origin[1]) / self.res
            ).astype(np.int32)
            inside = (
                active
                & (rows >= 0)
                & (rows < self.H)
                & (columns >= 0)
                & (columns < self.W)
            )
            candidates = np.flatnonzero(inside)
            if candidates.size:
                hits = candidates[
                    self.occupied[
                        self.H - 1 - rows[candidates], columns[candidates]
                    ]
                ]
                if hits.size:
                    ranges[hits] = max(self.min_range, float(distance))
                    active[hits] = False
                    if not np.any(active):
                        break
        return ranges.tolist()

    def _tick(self) -> None:
        sample = self._ground_truth_sample
        if sample is not None:
            x, y, yaw, stamp_sec, stamp_nanosec = sample
            # Apply the fixed base -> laser offset to the Gazebo model pose.
            try:
                laser_offset = self.tf_buffer.lookup_transform(
                    self.base_frame_id, self.frame_id, rclpy.time.Time()
                )
                offset_x = laser_offset.transform.translation.x
                offset_y = laser_offset.transform.translation.y
                x += math.cos(yaw) * offset_x - math.sin(yaw) * offset_y
                y += math.sin(yaw) * offset_x + math.cos(yaw) * offset_y
                yaw = self._normalize_angle(
                    yaw + self._yaw(laser_offset.transform.rotation)
                )
            except Exception:
                # The offset is small; publishing from the model origin is a
                # safer bootstrap than feeding AMCL's estimate back to itself.
                pass
        else:
            # Ground truth can arrive shortly after the robot is spawned.
            # Odom is aligned with map at spawn and is only a startup fallback.
            try:
                transform = self.tf_buffer.lookup_transform(
                    "odom", self.frame_id, rclpy.time.Time()
                )
            except Exception as error:
                self.get_logger().debug(
                    f"No Gazebo pose or odom -> {self.frame_id} transform yet: {error}"
                )
                return
            x = transform.transform.translation.x
            y = transform.transform.translation.y
            yaw = self._yaw(transform.transform.rotation)
            stamp_sec = int(transform.header.stamp.sec)
            stamp_nanosec = int(transform.header.stamp.nanosec)
            if stamp_sec == 0 and stamp_nanosec == 0:
                stamp = self.get_clock().now().to_msg()
                stamp_sec = stamp.sec
                stamp_nanosec = stamp.nanosec

        stamp_ns = stamp_sec * 1_000_000_000 + stamp_nanosec
        if stamp_ns == self._last_scan_stamp_ns:
            return

        n = self.samples
        angle_min = -math.pi
        angle_max = math.pi
        inc = (angle_max - angle_min) / n
        ranges = self._raycast_scan(x, y, yaw, angle_min, inc, n)

        msg = LaserScan()
        msg.header.stamp.sec = stamp_sec
        msg.header.stamp.nanosec = stamp_nanosec
        msg.header.frame_id = self.frame_id
        msg.angle_min = angle_min
        msg.angle_max = angle_max
        msg.angle_increment = inc
        msg.range_min = self.min_range
        msg.range_max = self.max_range
        msg.scan_time = 1.0 / self.rate
        # All synthetic beams are raycast from the same Gazebo pose.
        msg.time_increment = 0.0
        msg.ranges = ranges
        msg.intensities = [0.0] * n
        self.publisher.publish(msg)
        self._last_scan_stamp_ns = stamp_ns


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MapLidar()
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
