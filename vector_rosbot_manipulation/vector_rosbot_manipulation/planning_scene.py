"""Resolve the deliberately small MoveIt planning scene used for picking."""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
from typing import Mapping, Sequence
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory


class PlanningSceneConfigError(ValueError):
    """Raised when the minimal scene could silently omit required geometry."""


def _finite_vector(value: object, size: int, context: str) -> tuple[float, ...]:
    if not isinstance(value, Sequence) or isinstance(value, (str, bytes)):
        raise PlanningSceneConfigError(f"{context} must contain {size} numbers")
    try:
        result = tuple(float(item) for item in value)
    except (TypeError, ValueError) as error:
        raise PlanningSceneConfigError(f"{context} must contain numbers") from error
    if len(result) != size or not all(math.isfinite(item) for item in result):
        raise PlanningSceneConfigError(f"{context} must contain {size} finite numbers")
    return result


def _quaternion_from_rpy(rpy: Sequence[float]) -> tuple[float, float, float, float]:
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


@dataclass(frozen=True)
class FixedSceneObject:
    object_id: str
    active_region: str
    add_after_base_stopped: bool
    remove_before_navigation: bool
    frame_id: str
    primitive: str
    dimensions: tuple[float, ...]
    position: tuple[float, float, float]
    orientation: tuple[float, float, float, float]
    source: Mapping[str, str]

    def make_collision_object(self):
        """Build a MoveIt CollisionObject in the configured source frame."""

        from geometry_msgs.msg import Pose
        from moveit_msgs.msg import CollisionObject
        from shape_msgs.msg import SolidPrimitive

        primitive_types = {
            "box": SolidPrimitive.BOX,
            "sphere": SolidPrimitive.SPHERE,
            "cylinder": SolidPrimitive.CYLINDER,
        }
        result = CollisionObject()
        result.header.frame_id = self.frame_id
        result.id = self.object_id
        result.operation = CollisionObject.ADD

        shape = SolidPrimitive()
        shape.type = primitive_types[self.primitive]
        shape.dimensions = list(self.dimensions)
        result.primitives.append(shape)

        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = self.position
        (
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        ) = self.orientation
        result.primitive_poses.append(pose)
        return result


class MinimalPlanningScene:
    """Load fixed support surfaces without importing the room environment."""

    _DIMENSION_COUNTS = {"box": 3, "sphere": 1, "cylinder": 2}

    def __init__(self, config_file: str | Path):
        self.config_file = Path(config_file)
        with self.config_file.open("r", encoding="utf-8") as stream:
            document = yaml.safe_load(stream)
        if not isinstance(document, dict) or document.get("schema_version") != 1:
            raise PlanningSceneConfigError("planning scene must use schema_version: 1")
        if document.get("mode") != "minimal_fixed":
            raise PlanningSceneConfigError("planning scene mode must be minimal_fixed")

        robot = document.get("robot_collision_geometry", {})
        if robot.get("source") != "robot_description":
            raise PlanningSceneConfigError(
                "robot collision geometry must come from robot_description"
            )
        links = robot.get("required_links", [])
        if not isinstance(links, list) or not links or not all(
            isinstance(link, str) and link for link in links
        ):
            raise PlanningSceneConfigError("required_links must be a non-empty string list")
        self.required_robot_links = tuple(links)

        environment = document.get("environment", {})
        if environment.get("import_all_world_geometry") is not False:
            raise PlanningSceneConfigError("room-wide world geometry must remain disabled")
        if environment.get("use_occupancy_map") is not False:
            raise PlanningSceneConfigError("MoveIt occupancy-map input must remain disabled")
        definitions = environment.get("objects", {})
        if not isinstance(definitions, dict) or not definitions:
            raise PlanningSceneConfigError("at least one fixed scene object is required")
        self.objects = {
            object_id: self._parse_object(object_id, definition)
            for object_id, definition in definitions.items()
        }

    @classmethod
    def from_installed_config(cls) -> "MinimalPlanningScene":
        share = Path(get_package_share_directory("vector_rosbot_manipulation"))
        return cls(share / "config" / "planning_scene" / "minimal_dining_table.yaml")

    @classmethod
    def _parse_object(cls, object_id: str, definition: object) -> FixedSceneObject:
        if not isinstance(object_id, str) or not object_id:
            raise PlanningSceneConfigError("scene object id must be a non-empty string")
        if not isinstance(definition, dict):
            raise PlanningSceneConfigError(f"{object_id}: definition must be a mapping")
        primitive = str(definition.get("primitive", ""))
        if primitive not in cls._DIMENSION_COUNTS:
            raise PlanningSceneConfigError(f"{object_id}: unsupported primitive {primitive!r}")
        dimensions = _finite_vector(
            definition.get("dimensions"),
            cls._DIMENSION_COUNTS[primitive],
            f"{object_id} dimensions",
        )
        if any(dimension <= 0.0 for dimension in dimensions):
            raise PlanningSceneConfigError(f"{object_id}: dimensions must be positive")
        pose = definition.get("pose", {})
        if not isinstance(pose, dict):
            raise PlanningSceneConfigError(f"{object_id}: pose must be a mapping")
        position = _finite_vector(pose.get("xyz"), 3, f"{object_id} pose.xyz")
        rpy = _finite_vector(pose.get("rpy"), 3, f"{object_id} pose.rpy")
        source = definition.get("source", {})
        if not isinstance(source, dict) or not source.get("uri"):
            raise PlanningSceneConfigError(f"{object_id}: source.uri is required")
        frame_id = str(definition.get("frame_id", "")).strip()
        active_region = str(definition.get("active_region", "")).strip()
        if not frame_id or not active_region:
            raise PlanningSceneConfigError(
                f"{object_id}: frame_id and active_region are required"
            )
        return FixedSceneObject(
            object_id=object_id,
            active_region=active_region,
            add_after_base_stopped=definition.get("add_after_base_stopped") is True,
            remove_before_navigation=definition.get("remove_before_navigation") is True,
            frame_id=frame_id,
            primitive=primitive,
            dimensions=dimensions,
            position=position,
            orientation=_quaternion_from_rpy(rpy),
            source={str(key): str(value) for key, value in source.items()},
        )

    def collision_objects_for_region(self, region: str) -> tuple[object, ...]:
        """Return only the fixed geometry activated for one named waypoint."""

        return tuple(
            scene_object.make_collision_object()
            for scene_object in self.objects.values()
            if scene_object.active_region == region
        )

    def validate_robot_description(self, robot_description: str) -> None:
        """Confirm that required self-collision links were not dropped from URDF."""

        try:
            root = ET.fromstring(robot_description)
        except ET.ParseError as error:
            raise PlanningSceneConfigError(f"invalid robot_description XML: {error}") from error
        collision_links = {
            link.get("name")
            for link in root.findall("link")
            if link.find("collision") is not None
        }
        missing = sorted(set(self.required_robot_links) - collision_links)
        if missing:
            raise PlanningSceneConfigError(
                "robot_description lacks collision geometry for: " + ", ".join(missing)
            )

    def as_moveit_parameters(self) -> dict[str, object]:
        return {
            "required_robot_links": list(self.required_robot_links),
            "objects": {
                object_id: asdict(scene_object)
                for object_id, scene_object in self.objects.items()
            },
        }


def main() -> None:
    parser = argparse.ArgumentParser(description="Inspect the minimal MoveIt scene")
    parser.add_argument("--config", type=Path, help="Override planning-scene YAML path")
    arguments = parser.parse_args()
    scene = (
        MinimalPlanningScene(arguments.config)
        if arguments.config
        else MinimalPlanningScene.from_installed_config()
    )
    print(json.dumps(scene.as_moveit_parameters(), indent=2))


if __name__ == "__main__":
    main()
