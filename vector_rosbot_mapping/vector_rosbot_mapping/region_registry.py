"""Serve manually verified room and table poses from one YAML file."""

from pathlib import Path
from typing import Any, Dict

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from vector_rosbot_interfaces.srv import GetRegion


class RegionRegistry(Node):
    def __init__(self) -> None:
        super().__init__("region_registry")
        self.declare_parameter("regions_file", "")

        configured_path = str(self.get_parameter("regions_file").value)
        if configured_path:
            regions_path = Path(configured_path)
        else:
            regions_path = (
                Path(get_package_share_directory("vector_rosbot_mapping"))
                / "config"
                / "regions.yaml"
            )

        self.frame_id = "map"
        self.regions: Dict[str, Dict[str, Any]] = {}
        self._load(regions_path)
        self.service = self.create_service(
            GetRegion, "/vector/mapping/get_region", self._get_region
        )

    def _load(self, path: Path) -> None:
        try:
            data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        except (OSError, yaml.YAMLError) as error:
            self.get_logger().error(f"Cannot read regions file {path}: {error}")
            return

        self.frame_id = str(data.get("frame_id", "map"))
        self.regions = dict(data.get("regions", {}))
        self.get_logger().info(
            f"Loaded {len(self.regions)} named regions from {path}"
        )

    def _get_region(self, request, response):
        region = self.regions.get(request.name)
        if region is None:
            response.found = False
            response.message = (
                f"Unknown region '{request.name}'. "
                f"Available: {', '.join(sorted(self.regions)) or '(none)'}"
            )
            return response

        position = region.get("position", [0.0, 0.0, 0.0])
        orientation = region.get("orientation", [0.0, 0.0, 0.0, 1.0])
        if len(position) != 3 or len(orientation) != 4:
            response.found = False
            response.message = f"Region '{request.name}' has invalid YAML dimensions."
            return response

        response.pose.header.frame_id = self.frame_id
        response.pose.header.stamp = self.get_clock().now().to_msg()
        response.pose.pose.position.x = float(position[0])
        response.pose.pose.position.y = float(position[1])
        response.pose.pose.position.z = float(position[2])
        response.pose.pose.orientation.x = float(orientation[0])
        response.pose.pose.orientation.y = float(orientation[1])
        response.pose.pose.orientation.z = float(orientation[2])
        response.pose.pose.orientation.w = float(orientation[3])
        response.found = True

        verified = bool(region.get("verified", False))
        response.message = "verified" if verified else "UNVERIFIED example pose"
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RegionRegistry()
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
