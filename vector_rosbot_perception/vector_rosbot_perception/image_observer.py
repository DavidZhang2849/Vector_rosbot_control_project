"""Minimal camera subscriber: replace its TODO with the chosen detector."""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class ImageObserver(Node):
    def __init__(self) -> None:
        super().__init__("image_observer")
        self.declare_parameter("image_topic", "/camera/color/image_raw")
        image_topic = str(self.get_parameter("image_topic").value)
        self.frame_count = 0
        self.subscription = self.create_subscription(
            Image, image_topic, self._on_image, qos_profile_sensor_data
        )
        self.get_logger().info(f"Waiting for images on {image_topic}")

    def _on_image(self, image: Image) -> None:
        self.frame_count += 1
        if self.frame_count == 1:
            self.get_logger().info(
                f"First image received: {image.width}x{image.height}, "
                f"frame={image.header.frame_id!r}. "
                "TODO: run detector and publish 2D boxes."
            )
        # Do not put slow inference directly in a subscription callback.
        # A later implementation should queue only the newest frame for a worker.


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ImageObserver()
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
