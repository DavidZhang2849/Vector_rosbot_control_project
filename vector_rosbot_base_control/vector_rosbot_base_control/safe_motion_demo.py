"""Publish one short velocity command only when explicitly enabled."""

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class SafeMotionDemo(Node):
    def __init__(self) -> None:
        super().__init__("safe_motion_demo")

        self.declare_parameter("enabled", False)
        self.declare_parameter("output_topic", "/vector/cmd_vel_raw")
        self.declare_parameter("linear_x", 0.05)
        self.declare_parameter("angular_z", 0.0)
        self.declare_parameter("duration", 1.0)

        self.enabled = bool(self.get_parameter("enabled").value)
        output_topic = self.get_parameter("output_topic").value
        self.linear_x = float(self.get_parameter("linear_x").value)
        self.angular_z = float(self.get_parameter("angular_z").value)
        self.duration = max(0.0, float(self.get_parameter("duration").value))

        self.publisher = self.create_publisher(Twist, output_topic, 10)
        self.started_at = self.get_clock().now()
        self.finished = False
        self.timer = self.create_timer(0.1, self._tick)

        if not self.enabled:
            self.get_logger().info(
                "Motion demo is disabled. Set enabled:=true only in a clear simulator."
            )

    def _tick(self) -> None:
        if self.finished or not self.enabled:
            return

        elapsed = (self.get_clock().now() - self.started_at).nanoseconds / 1e9
        command = Twist()
        if elapsed < self.duration:
            command.linear.x = self.linear_x
            command.angular.z = self.angular_z
        else:
            self.finished = True
            self.get_logger().info("Motion demo complete; publishing stop.")
        self.publisher.publish(command)

    def publish_stop(self) -> None:
        self.publisher.publish(Twist())


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SafeMotionDemo()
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
