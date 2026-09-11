"""Gate all Nav2 motion, including recoveries, on fresh obstacle observations."""

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def scans_are_fresh(now, stamps, timeout):
    """A missing, old or future-dated scan must not authorise movement."""
    stamps = tuple(stamps)
    return bool(stamps) and all(
        stamp is not None and 0.0 <= now - stamp <= timeout for stamp in stamps
    )


class ScanWatchdog(Node):
    def __init__(self):
        super().__init__("scan_watchdog")
        self.declare_parameter("input_topic", "/vector/cmd_vel_smoothed")
        self.declare_parameter("output_topic", "/vector/cmd_vel_raw")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("scene_scan_topic", "/scan_obstacles")
        self.declare_parameter("require_scene_scan", True)
        self.declare_parameter("scan_timeout", 0.2)
        self.timeout = float(self.get_parameter("scan_timeout").value)
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError("scan_timeout must be positive and finite")
        topics = [self.get_parameter("scan_topic").value]
        if self.get_parameter("require_scene_scan").value:
            topics.append(self.get_parameter("scene_scan_topic").value)
        self.stamps = {topic: None for topic in topics}
        self.scans = [self.create_subscription(
            LaserScan, topic, lambda msg, t=topic: self.on_scan(t, msg),
            qos_profile_sensor_data,
        ) for topic in self.stamps]
        self.publisher = self.create_publisher(
            Twist, self.get_parameter("output_topic").value, 10
        )
        self.command = self.create_subscription(
            Twist, self.get_parameter("input_topic").value, self.on_command, 10
        )
        self.moving = False
        self.blocked = None
        self.timer = self.create_timer(0.05, self.check_timeout)
        self.get_logger().info(f"Motion requires fresh scans: {', '.join(topics)}")

    def now_seconds(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_scan(self, topic, scan):
        # +inf is a legitimate clear ray; empty/all-NaN scans are not evidence
        # of free space. Use acquisition time, so delayed delivery is not fresh.
        valid = any(
            value == math.inf or
            (math.isfinite(value) and scan.range_min <= value <= scan.range_max)
            for value in scan.ranges
        )
        self.stamps[topic] = (
            scan.header.stamp.sec + scan.header.stamp.nanosec / 1e9
            if valid else None
        )

    def fresh(self):
        return scans_are_fresh(self.now_seconds(), self.stamps.values(), self.timeout)

    def on_command(self, command):
        blocked = not self.fresh()
        if blocked != self.blocked:
            if blocked:
                self.get_logger().warning("Obstacle scan missing/stale: stopping Nav2 motion.")
            elif self.blocked is not None:
                self.get_logger().info("Obstacle scans recovered; Nav2 motion enabled.")
            self.blocked = blocked
        safe = Twist() if blocked else command
        self.publisher.publish(safe)
        self.moving = any(abs(v) > 1e-6 for v in (
            safe.linear.x, safe.linear.y, safe.angular.z))

    def check_timeout(self):
        if self.moving and not self.fresh():
            self.on_command(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = ScanWatchdog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publisher.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
