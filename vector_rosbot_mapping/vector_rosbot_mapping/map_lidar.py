"""Publish a realistic /scan by raycasting the saved occupancy map.

Gazebo's gpu_lidar does not produce real reflections on the RTX 50xx GPUs used
in this workspace, so AMCL never gets usable walls to localise against.  This
node replaces that broken source: it reads the robot's pose in the ``map``
frame (TF ``map -> laser``) and casts rays through the offline occupancy grid,
publishing a LaserScan that agrees with the map.  AMCL then localises and Nav2
can plan.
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
from tf2_ros import Buffer, TransformListener


class MapLidar(Node):
    def __init__(self) -> None:
        super().__init__("map_lidar")
        self.declare_parameter("map_file", "")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("frame_id", "laser")
        self.declare_parameter("rate", 10.0)
        self.declare_parameter("max_range", 12.0)
        self.declare_parameter("min_range", 0.05)
        self.declare_parameter("samples", 360)

        map_file = str(self.get_parameter("map_file").value)
        self._load_map(map_file)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.publisher = self.create_publisher(
            LaserScan, str(self.get_parameter("scan_topic").value), profile
        )
        self.timer = self.create_timer(
            1.0 / max(1.0, float(self.get_parameter("rate").value)), self._tick
        )

        self.max_range = float(self.get_parameter("max_range").value)
        self.min_range = float(self.get_parameter("min_range").value)
        self.samples = int(self.get_parameter("samples").value)
        self.frame_id = str(self.get_parameter("frame_id").value)

    def _load_map(self, map_file: str) -> None:
        if not map_file:
            map_file = (
                str(get_package_share_directory("vector_rosbot_mapping"))
                + "/maps/wpr_fresh_map.yaml"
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
        done = self.occupied
        self.get_logger().info(
            f"Map {self.W}x{self.H}, res={self.res}, origin={self.origin.tolist()}"
        )

    def _world_to_pixel(self, x: float, y: float):
        # Returns (col, row_bottom) for a world point in the map frame.
        col = (x - self.origin[0]) / self.res
        row_bottom = (y - self.origin[1]) / self.res
        return col, row_bottom

    def _raycast(self, x, y, yaw, angle):
        """Distance to the first occupied cell along a ray, else max_range."""
        phi = yaw + angle
        step = self.res * 0.5
        total = self.max_range
        for d in np.arange(step, total + step, step):
            ex = x + d * math.cos(phi)
            ey = y + d * math.sin(phi)
            col, row_bottom = self._world_to_pixel(ex, ey)
            r = int(round(row_bottom))
            c = int(round(col))
            if 0 <= r < self.H and 0 <= c < self.W:
                if self.occupied[self.H - 1 - r, c]:
                    return max(self.min_range, d)
            elif not (0 <= r < self.H or 0 <= c < self.W):
                # Outside the map bounds: treat as free until max_range.
                pass
        return total

    def _tick(self) -> None:
        # Bootstrap: AMCL only publishes map->odom after it sees a laser scan,
        # but we need a frame to raycast from first.  Until the map frame
        # exists, map->odom is the identity (initial_pose == odom origin), so
        # the odom laser pose is a valid map pose.  Once AMCL is up we switch
        # to the map frame.
        target = "map"
        transform = None
        try:
            transform = self.tf_buffer.lookup_transform(
                target, self.frame_id, rclpy.time.Time()
            )
        except Exception:
            try:
                target = "odom"
                transform = self.tf_buffer.lookup_transform(
                    target, self.frame_id, rclpy.time.Time()
                )
            except Exception as error:
                self.get_logger().debug(
                    f"No map/odom -> {self.frame_id} transform yet: {error}"
                )
                return

        x = transform.transform.translation.x
        y = transform.transform.translation.y
        # yaw of the laser frame in map.
        q = transform.transform.rotation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

        n = self.samples
        angle_min = -math.pi
        angle_max = math.pi
        inc = (angle_max - angle_min) / n
        ranges = []
        for i in range(n):
            angle = angle_min + (i + 0.5) * inc
            ranges.append(self._raycast(x, y, yaw, angle))

        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.angle_min = angle_min
        msg.angle_max = angle_max
        msg.angle_increment = inc
        msg.range_min = self.min_range
        msg.range_max = self.max_range
        msg.ranges = ranges
        msg.intensities = [0.0] * n
        self.publisher.publish(msg)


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
