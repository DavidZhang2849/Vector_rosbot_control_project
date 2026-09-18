"""Publish simulation ground-truth odometry for the robot itself.

This is a localisation input only. It never reads object names, object poses,
world/SDF files, or scoring truth. Pair it with ``odom_source:=gazebo`` so the
wheel odometry TF publisher is not started at the same time.
"""

import math

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster


class GazeboOdom(Node):
    def __init__(self) -> None:
        super().__init__("gazebo_odom")
        self.declare_parameter("model_name", "rosbot")
        self.declare_parameter("ground_truth_topic", "/gazebo/dynamic_pose")
        self.declare_parameter("odom_topic", "/odometry/ground_truth")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("publish_rate", 50.0)

        self.model_name = str(self.get_parameter("model_name").value)
        self.odom_frame = str(self.get_parameter("odom_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        rate = max(1.0, float(self.get_parameter("publish_rate").value))

        self._pose = None
        self._pose_stamp = None
        self._last_pose = None
        self._last_stamp_ns = None
        self._twist = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

        self.broadcaster = TransformBroadcaster(self)
        self.publisher = self.create_publisher(
            Odometry, str(self.get_parameter("odom_topic").value), 10
        )
        self.create_subscription(
            TFMessage,
            str(self.get_parameter("ground_truth_topic").value),
            self._on_pose,
            10,
        )
        self.create_timer(1.0 / rate, self._publish)
        self.get_logger().info(
            f"Publishing {self.odom_frame} -> {self.base_frame} from the Gazebo "
            f"pose of model '{self.model_name}'"
        )

    @staticmethod
    def _yaw(rotation) -> float:
        return math.atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z),
        )

    def _on_pose(self, message: TFMessage) -> None:
        for transform in message.transforms:
            if transform.child_frame_id.lstrip("/") != self.model_name:
                continue
            sec = int(transform.header.stamp.sec)
            nanosec = int(transform.header.stamp.nanosec)
            if sec == 0 and nanosec == 0:
                now = self.get_clock().now().to_msg()
                sec, nanosec = now.sec, now.nanosec
            self._pose = transform.transform
            self._pose_stamp = (sec, nanosec)
            self._update_twist()
            return

    def _update_twist(self) -> None:
        stamp_ns = self._pose_stamp[0] * 1_000_000_000 + self._pose_stamp[1]
        if self._last_pose is None or stamp_ns <= (self._last_stamp_ns or 0):
            self._last_pose = self._pose
            self._last_stamp_ns = stamp_ns
            return
        dt = (stamp_ns - self._last_stamp_ns) / 1e9
        if dt <= 0.0:
            return
        dx = self._pose.translation.x - self._last_pose.translation.x
        dy = self._pose.translation.y - self._last_pose.translation.y
        yaw = self._yaw(self._pose.rotation)
        previous_yaw = self._yaw(self._last_pose.rotation)
        dyaw = math.atan2(
            math.sin(yaw - previous_yaw), math.cos(yaw - previous_yaw)
        )
        midpoint_yaw = yaw - 0.5 * dyaw
        self._twist = (
            (dx * math.cos(midpoint_yaw) + dy * math.sin(midpoint_yaw)) / dt,
            (-dx * math.sin(midpoint_yaw) + dy * math.cos(midpoint_yaw)) / dt,
            0.0,
            0.0,
            0.0,
            dyaw / dt,
        )
        self._last_pose = self._pose
        self._last_stamp_ns = stamp_ns

    def _publish(self) -> None:
        if self._pose is None:
            return
        stamp = self.get_clock().now().to_msg()

        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = self.odom_frame
        transform.child_frame_id = self.base_frame
        transform.transform = self._pose
        self.broadcaster.sendTransform(transform)

        odometry = Odometry()
        odometry.header.stamp = stamp
        odometry.header.frame_id = self.odom_frame
        odometry.child_frame_id = self.base_frame
        odometry.pose.pose.position.x = self._pose.translation.x
        odometry.pose.pose.position.y = self._pose.translation.y
        odometry.pose.pose.position.z = self._pose.translation.z
        odometry.pose.pose.orientation = self._pose.rotation
        odometry.pose.covariance = [
            1e-4, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 1e-4, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 1e-4, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 1e-3, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 1e-3, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 1e-3,
        ]
        (
            odometry.twist.twist.linear.x,
            odometry.twist.twist.linear.y,
            odometry.twist.twist.linear.z,
            odometry.twist.twist.angular.x,
            odometry.twist.twist.angular.y,
            odometry.twist.twist.angular.z,
        ) = self._twist
        self.publisher.publish(odometry)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GazeboOdom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
