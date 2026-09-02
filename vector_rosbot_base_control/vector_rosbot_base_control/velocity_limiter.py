"""Limit velocity commands and stop the base when commands become stale."""

import math
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.time import Time


def clamp(value: float, lower: float, upper: float) -> float:
    """Return value inside [lower, upper]; non-finite input becomes zero."""
    if not math.isfinite(value):
        return 0.0
    return max(lower, min(value, upper))


class VelocityLimiter(Node):
    """A small safety layer between planners/demos and the real cmd_vel topic."""

    def __init__(self) -> None:
        super().__init__("velocity_limiter")

        self.declare_parameter("input_topic", "/vector/cmd_vel_raw")
        self.declare_parameter("output_topic", "/cmd_vel")
        self.declare_parameter("max_linear_x", 0.25)
        self.declare_parameter("max_linear_y", 0.0)
        self.declare_parameter("max_angular_z", 0.6)
        self.declare_parameter("command_timeout", 0.5)

        input_topic = self.get_parameter("input_topic").value
        output_topic = self.get_parameter("output_topic").value
        self.max_linear_x = float(self.get_parameter("max_linear_x").value)
        self.max_linear_y = float(self.get_parameter("max_linear_y").value)
        self.max_angular_z = float(self.get_parameter("max_angular_z").value)
        self.command_timeout = float(self.get_parameter("command_timeout").value)

        self.publisher = self.create_publisher(Twist, output_topic, 10)
        self.subscription = self.create_subscription(
            Twist, input_topic, self._on_command, 10
        )
        self.watchdog = self.create_timer(0.1, self._check_timeout)

        self.last_command_time: Optional[Time] = None
        self.base_is_moving = False
        self.get_logger().info(
            f"Limiting {input_topic} -> {output_topic}; "
            f"timeout={self.command_timeout:.2f}s"
        )

    def _on_command(self, message: Twist) -> None:
        safe = Twist()
        safe.linear.x = clamp(
            message.linear.x, -self.max_linear_x, self.max_linear_x
        )
        safe.linear.y = clamp(
            message.linear.y, -self.max_linear_y, self.max_linear_y
        )
        safe.angular.z = clamp(
            message.angular.z, -self.max_angular_z, self.max_angular_z
        )

        self.publisher.publish(safe)
        self.last_command_time = self.get_clock().now()
        self.base_is_moving = any(
            abs(value) > 1e-6
            for value in (safe.linear.x, safe.linear.y, safe.angular.z)
        )

    def _check_timeout(self) -> None:
        if self.last_command_time is None or not self.base_is_moving:
            return

        age = (self.get_clock().now() - self.last_command_time).nanoseconds / 1e9
        if age > self.command_timeout:
            self.publish_stop()
            self.get_logger().warning(
                "Velocity command timed out; published a zero command."
            )

    def publish_stop(self) -> None:
        self.publisher.publish(Twist())
        self.base_is_moving = False


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VelocityLimiter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publish_stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
