"""Publish the simulation wheel odometry pose as ``odom -> base_link`` TF."""

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class WheelOdometryTransform(Node):
    """Bridge a valid wheel odometry pose into the TF tree.

    The vendor Gazebo IMU currently reports zeros on this machine, so its EKF
    transform barely changes while ``/odometry/wheels`` remains valid.
    """

    def __init__(self) -> None:
        super().__init__("wheel_odometry_tf")
        self.declare_parameter("odom_topic", "/odometry/wheels")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("publish_rate", 50.0)
        self.declare_parameter("max_extrapolation", 0.1)

        self.odom_frame = str(self.get_parameter("odom_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.publish_rate = max(
            1.0, float(self.get_parameter("publish_rate").value)
        )
        self.max_extrapolation = max(
            0.0, float(self.get_parameter("max_extrapolation").value)
        )
        topic = str(self.get_parameter("odom_topic").value)

        self.broadcaster = TransformBroadcaster(self)
        self.latest_odometry = None
        self.subscription = self.create_subscription(
            Odometry, topic, self._on_odometry, 20
        )
        self.timer = self.create_timer(
            1.0 / self.publish_rate, self._publish_transform
        )
        self.get_logger().info(
            f"Publishing {self.odom_frame} -> {self.base_frame} at "
            f"{self.publish_rate:.1f} Hz from {topic}."
        )

    def _on_odometry(self, message: Odometry) -> None:
        self.latest_odometry = message
        # Preserve every exact wheel-odometry sample for timestamped scan
        # lookups; the timer fills the intervals between these samples.
        if message.header.stamp.sec or message.header.stamp.nanosec:
            self._broadcast(message, message.header.stamp, 0.0)

    @staticmethod
    def _yaw(rotation) -> float:
        return math.atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z),
        )

    def _publish_transform(self) -> None:
        message = self.latest_odometry
        if message is None:
            return

        now = self.get_clock().now()
        source_stamp_ns = (
            int(message.header.stamp.sec) * 1_000_000_000
            + int(message.header.stamp.nanosec)
        )
        if source_stamp_ns == 0:
            source_stamp_ns = now.nanoseconds
        age = (now.nanoseconds - source_stamp_ns) / 1_000_000_000.0
        if age < 0.0:
            age = 0.0
        if age > self.max_extrapolation:
            # Do not publish a current-looking TF from stale odometry.
            return

        self._broadcast(message, now.to_msg(), age)

    def _broadcast(self, message: Odometry, stamp, age: float) -> None:
        """Broadcast one exact or short-horizon extrapolated odometry pose."""

        pose = message.pose.pose
        twist = message.twist.twist
        yaw = self._yaw(pose.orientation)
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)

        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = self.odom_frame
        transform.child_frame_id = self.base_frame
        transform.transform.translation.x = (
            pose.position.x
            + (twist.linear.x * cos_yaw - twist.linear.y * sin_yaw) * age
        )
        transform.transform.translation.y = (
            pose.position.y
            + (twist.linear.x * sin_yaw + twist.linear.y * cos_yaw) * age
        )
        transform.transform.translation.z = pose.position.z
        extrapolated_yaw = yaw + twist.angular.z * age
        transform.transform.rotation.z = math.sin(extrapolated_yaw * 0.5)
        transform.transform.rotation.w = math.cos(extrapolated_yaw * 0.5)
        self.broadcaster.sendTransform(transform)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WheelOdometryTransform()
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
