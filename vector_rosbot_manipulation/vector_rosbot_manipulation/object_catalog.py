"""Load WPR SDF collision geometry and expose MoveIt CollisionObjects.

The YAML catalog owns grasp semantics only.  Collision dimensions, local poses,
and mesh resources are read from the referenced SDF at runtime so they cannot
silently diverge from the Gazebo model.
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import re
from typing import Callable, Mapping, Sequence
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory


class ObjectCatalogError(ValueError):
    """Raised when catalog or SDF data cannot be converted safely."""


@dataclass(frozen=True)
class LocalPose:
    position: tuple[float, float, float]
    orientation: tuple[float, float, float, float]


@dataclass(frozen=True)
class AxisAlignedBounds:
    """Axis-aligned bounds expressed in an SDF model's coordinate frame."""

    minimum: tuple[float, float, float]
    maximum: tuple[float, float, float]

    @property
    def dimensions(self) -> tuple[float, float, float]:
        return tuple(
            self.maximum[index] - self.minimum[index] for index in range(3)
        )

    @property
    def center(self) -> tuple[float, float, float]:
        return tuple(
            (self.maximum[index] + self.minimum[index]) / 2.0
            for index in range(3)
        )


@dataclass(frozen=True)
class CollisionGeometry:
    """One MoveIt geometry, with its pose relative to the SDF model origin."""

    kind: str
    primitive_type: str | None
    # MoveIt ordering: box=[x,y,z], sphere=[radius], cylinder=[height,radius].
    dimensions: tuple[float, ...]
    mesh_resource: str | None
    mesh_scale: tuple[float, float, float]
    local_pose: LocalPose


@dataclass(frozen=True)
class ResolvedObject:
    canonical_name: str
    source_sdf: str
    pose_reference: str
    geometries: tuple[CollisionGeometry, ...]
    grasp: Mapping[str, object]

    def as_moveit_parameters(self) -> dict[str, object]:
        """Return a JSON/YAML-safe representation consumed by a pick server."""

        return asdict(self)

    def make_collision_object(
        self,
        object_pose,
        object_id: str | None = None,
        mesh_loader: Callable[[str, Sequence[float]], object] | None = None,
    ):
        """Build ``moveit_msgs/CollisionObject`` at an observed model pose.

        Primitive SDF geometries need no callback.  For mesh entries, pass a
        loader backed by geometric_shapes/Assimp; it receives a package URI and
        xyz scale and must return ``shape_msgs/Mesh``.
        """

        from geometry_msgs.msg import Pose
        from moveit_msgs.msg import CollisionObject
        from shape_msgs.msg import SolidPrimitive

        result = CollisionObject()
        result.header = object_pose.header
        result.pose = object_pose.pose
        result.id = object_id or self.canonical_name
        result.type.key = self.canonical_name
        result.operation = CollisionObject.ADD

        primitive_types = {
            "box": SolidPrimitive.BOX,
            "sphere": SolidPrimitive.SPHERE,
            "cylinder": SolidPrimitive.CYLINDER,
        }
        for geometry in self.geometries:
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = geometry.local_pose.position
            (
                pose.orientation.x,
                pose.orientation.y,
                pose.orientation.z,
                pose.orientation.w,
            ) = geometry.local_pose.orientation
            if geometry.kind == "primitive":
                primitive = SolidPrimitive()
                primitive.type = primitive_types[geometry.primitive_type]
                primitive.dimensions = list(geometry.dimensions)
                result.primitives.append(primitive)
                result.primitive_poses.append(pose)
            else:
                if mesh_loader is None:
                    raise ObjectCatalogError(
                        f"{self.canonical_name!r} uses mesh {geometry.mesh_resource}; "
                        "provide a geometric_shapes-compatible mesh_loader"
                    )
                result.meshes.append(mesh_loader(geometry.mesh_resource, geometry.mesh_scale))
                result.mesh_poses.append(pose)
        return result


GRASP_MODES: tuple[str, ...] = ("side", "top")


def grasp_mode(resolved_object: ResolvedObject) -> str:
    """Return the profile's preferred grasp mode.

    Every profile declares ``preferred_mode``.  Profiles that prefer ``top``
    (round/low cylinders, flat boxes and apple) are grasped from directly
    above the object; every other profile, including ``irregular_mesh`` and
    ``bowl_rim``, keeps the validated side grasp.  An object entry may still
    override the profile mode through its own ``grasp`` mapping.
    """

    mode = str(resolved_object.grasp.get("preferred_mode", "side")).strip().lower()
    if mode not in GRASP_MODES:
        raise ObjectCatalogError(
            f"{resolved_object.canonical_name}: unsupported preferred_mode "
            f"{mode!r}; expected one of {', '.join(GRASP_MODES)}"
        )
    return mode


def _normalise_name(value: str) -> str:
    return re.sub(r"_+", "_", re.sub(r"[^a-z0-9]+", "_", value.lower())).strip("_")


def _numbers(text: str | None, count: int, context: str) -> tuple[float, ...]:
    try:
        values = tuple(float(value) for value in (text or "").split())
    except ValueError as error:
        raise ObjectCatalogError(f"Invalid numeric value in {context}: {text!r}") from error
    if len(values) != count or not all(math.isfinite(value) for value in values):
        raise ObjectCatalogError(f"Expected {count} finite values in {context}: {text!r}")
    return values


def _quaternion_from_rpy(roll: float, pitch: float, yaw: float) -> tuple[float, ...]:
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def _multiply_quaternions(left: Sequence[float], right: Sequence[float]) -> tuple[float, ...]:
    lx, ly, lz, lw = left
    rx, ry, rz, rw = right
    return (
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
        lw * rw - lx * rx - ly * ry - lz * rz,
    )


def _rotate(vector: Sequence[float], quaternion: Sequence[float]) -> tuple[float, ...]:
    x, y, z = vector
    qx, qy, qz, qw = quaternion
    # Equivalent to q * [v, 0] * inverse(q), expanded to avoid extra dependencies.
    tx = 2.0 * (qy * z - qz * y)
    ty = 2.0 * (qz * x - qx * z)
    tz = 2.0 * (qx * y - qy * x)
    return (
        x + qw * tx + qy * tz - qz * ty,
        y + qw * ty + qz * tx - qx * tz,
        z + qw * tz + qx * ty - qy * tx,
    )


def _pose_from_sdf(text: str | None, context: str) -> LocalPose:
    values = (0.0,) * 6 if not (text or "").strip() else _numbers(text, 6, context)
    return LocalPose(values[:3], _quaternion_from_rpy(*values[3:]))


def _compose(left: LocalPose, right: LocalPose) -> LocalPose:
    translated = _rotate(right.position, left.orientation)
    return LocalPose(
        tuple(left.position[index] + translated[index] for index in range(3)),
        _multiply_quaternions(left.orientation, right.orientation),
    )


def _package_resource_path(resource: str) -> Path:
    if not resource.startswith("package://"):
        raise ObjectCatalogError(
            f"Expected package:// mesh resource, got {resource!r}"
        )
    package_and_path = resource[len("package://"):]
    package_name, separator, relative_path = package_and_path.partition("/")
    if not separator or not relative_path:
        raise ObjectCatalogError(f"Incomplete package resource: {resource!r}")
    return Path(get_package_share_directory(package_name)) / relative_path


def _collada_local_bounds(
    resource: str, scale: Sequence[float]
) -> AxisAlignedBounds:
    """Read conservative XYZ bounds from the WPR COLLADA collision mesh.

    The WPR collision assets store their SDF-facing coordinates directly in
    the POSITION arrays, including the older files whose ``up_axis`` metadata
    is stale.  Applying the declared metric unit and SDF mesh scale reproduces
    the dimensions Gazebo uses without introducing a second object catalogue.
    """

    path = _package_resource_path(resource)
    if path.suffix.lower() != ".dae":
        raise ObjectCatalogError(
            f"Only COLLADA mesh bounds are supported for grasping: {resource}"
        )
    try:
        root = ET.parse(path).getroot()
    except (OSError, ET.ParseError) as error:
        raise ObjectCatalogError(f"Cannot read COLLADA mesh {path}: {error}") from error

    def local_name(element) -> str:
        return element.tag.rsplit("}", 1)[-1]

    unit = 1.0
    for element in root.iter():
        if local_name(element) == "unit":
            try:
                unit = float(element.get("meter", "1"))
            except ValueError as error:
                raise ObjectCatalogError(
                    f"Invalid COLLADA unit in {path}: {element.get('meter')!r}"
                ) from error
            break
    if unit <= 0.0 or len(scale) != 3 or any(value <= 0.0 for value in scale):
        raise ObjectCatalogError(f"Invalid COLLADA unit or mesh scale for {resource}")

    points: list[tuple[float, float, float]] = []
    for element in root.iter():
        identifier = element.get("id", "").lower()
        if local_name(element) != "float_array" or "position" not in identifier:
            continue
        try:
            values = [float(value) for value in (element.text or "").split()]
        except ValueError as error:
            raise ObjectCatalogError(
                f"Invalid POSITION array in COLLADA mesh {path}"
            ) from error
        if not values or len(values) % 3:
            raise ObjectCatalogError(
                f"COLLADA POSITION array is not XYZ triplets: {path}"
            )
        points.extend(
            (
                values[index] * unit * scale[0],
                values[index + 1] * unit * scale[1],
                values[index + 2] * unit * scale[2],
            )
            for index in range(0, len(values), 3)
        )
    if not points:
        raise ObjectCatalogError(f"COLLADA mesh has no POSITION data: {path}")
    return AxisAlignedBounds(
        tuple(min(point[index] for point in points) for index in range(3)),
        tuple(max(point[index] for point in points) for index in range(3)),
    )


def collision_geometry_bounds(geometry: CollisionGeometry) -> AxisAlignedBounds:
    """Return conservative model-frame bounds for one SDF collision."""

    if geometry.kind == "primitive" and geometry.primitive_type == "box":
        half = tuple(value / 2.0 for value in geometry.dimensions)
        local = AxisAlignedBounds(
            tuple(-value for value in half),
            half,
        )
    elif geometry.kind == "primitive" and geometry.primitive_type == "sphere":
        radius = geometry.dimensions[0]
        local = AxisAlignedBounds((-radius,) * 3, (radius,) * 3)
    elif geometry.kind == "primitive" and geometry.primitive_type == "cylinder":
        height, radius = geometry.dimensions
        local = AxisAlignedBounds(
            (-radius, -radius, -height / 2.0),
            (radius, radius, height / 2.0),
        )
    elif geometry.kind == "mesh" and geometry.mesh_resource:
        local = _collada_local_bounds(geometry.mesh_resource, geometry.mesh_scale)
    else:
        raise ObjectCatalogError("Unsupported collision geometry for bounds")

    corners = [
        (x, y, z)
        for x in (local.minimum[0], local.maximum[0])
        for y in (local.minimum[1], local.maximum[1])
        for z in (local.minimum[2], local.maximum[2])
    ]
    transformed = []
    for corner in corners:
        rotated = _rotate(corner, geometry.local_pose.orientation)
        transformed.append(
            tuple(
                rotated[index] + geometry.local_pose.position[index]
                for index in range(3)
            )
        )
    return AxisAlignedBounds(
        tuple(min(point[index] for point in transformed) for index in range(3)),
        tuple(max(point[index] for point in transformed) for index in range(3)),
    )


class ObjectCatalog:
    """Name-indexed grasp profiles backed by installed WPR model SDFs."""

    def __init__(self, catalog_file: str | Path, package_shares: Mapping[str, str] | None = None):
        self.catalog_file = Path(catalog_file)
        with self.catalog_file.open("r", encoding="utf-8") as stream:
            document = yaml.safe_load(stream)
        if not isinstance(document, dict) or document.get("schema_version") != 1:
            raise ObjectCatalogError("grasp object catalog must use schema_version: 1")
        self.source_package = str(document.get("source_package", "")).strip()
        self.pose_reference = str(document.get("pose_reference", "")).strip()
        self.defaults = document.get("defaults", {})
        self.profiles = document.get("profiles", {})
        self.objects = document.get("objects", {})
        if not self.source_package or not self.pose_reference or not self.objects:
            raise ObjectCatalogError("source_package, pose_reference and objects are required")
        self.package_shares = dict(package_shares or {})
        self.aliases: dict[str, str] = {}
        for canonical_name, definition in self.objects.items():
            normalised = _normalise_name(canonical_name)
            if normalised != canonical_name:
                raise ObjectCatalogError(
                    f"Object key must be canonical snake_case: {canonical_name}"
                )
            for alias in [canonical_name, *definition.get("aliases", [])]:
                key = _normalise_name(str(alias))
                existing = self.aliases.get(key)
                if existing is not None and existing != canonical_name:
                    raise ObjectCatalogError(f"Alias {alias!r} is ambiguous")
                self.aliases[key] = canonical_name

    @classmethod
    def from_installed_config(cls) -> "ObjectCatalog":
        share = Path(get_package_share_directory("vector_rosbot_manipulation"))
        return cls(share / "config" / "grasp_objects" / "catalog.yaml")

    @property
    def names(self) -> tuple[str, ...]:
        return tuple(sorted(self.objects))

    def canonical_name(self, requested_name: str) -> str:
        key = _normalise_name(requested_name)
        try:
            return self.aliases[key]
        except KeyError as error:
            raise ObjectCatalogError(
                f"Unknown grasp object {requested_name!r}; available: {', '.join(self.names)}"
            ) from error

    def _package_share(self, package_name: str) -> Path:
        if package_name in self.package_shares:
            return Path(self.package_shares[package_name])
        return Path(get_package_share_directory(package_name))

    def _resolve_package_uri(self, uri: str) -> Path:
        if not uri.startswith("package://"):
            raise ObjectCatalogError(f"Expected package:// SDF URI, got {uri!r}")
        package_and_path = uri[len("package://"):]
        package_name, separator, relative_path = package_and_path.partition("/")
        if not separator or not relative_path:
            raise ObjectCatalogError(f"Incomplete package URI: {uri!r}")
        return self._package_share(package_name) / relative_path

    def _mesh_resource(self, uri: str) -> str:
        if uri.startswith("package://"):
            return uri
        if not uri.startswith("model://"):
            raise ObjectCatalogError(f"Unsupported SDF mesh URI: {uri!r}")
        relative_path = uri[len("model://"):].lstrip("/")
        return f"package://{self.source_package}/models/{relative_path}"

    def resolve(self, requested_name: str) -> ResolvedObject:
        canonical = self.canonical_name(requested_name)
        definition = self.objects[canonical]
        profile_name = definition.get("profile")
        if profile_name not in self.profiles:
            raise ObjectCatalogError(f"{canonical}: unknown grasp profile {profile_name!r}")
        collision_config = dict(self.defaults.get("collision", {}))
        collision_config.update(definition.get("collision", {}))
        if collision_config != {
            "source": "sdf_collision",
            "representation": "auto",
        }:
            raise ObjectCatalogError(
                f"{canonical}: only automatic conversion of sdf_collision is supported"
            )
        grasp = dict(self.defaults.get("grasp", {}))
        grasp.update(self.profiles[profile_name])
        grasp.update(definition.get("grasp", {}))

        source_uri = str(definition.get("sdf", ""))
        source_path = self._resolve_package_uri(source_uri)
        if not source_path.is_file():
            raise ObjectCatalogError(f"{canonical}: SDF does not exist: {source_path}")
        try:
            root = ET.parse(source_path).getroot()
        except ET.ParseError as error:
            raise ObjectCatalogError(f"{canonical}: invalid SDF XML: {error}") from error
        model = root.find("model")
        if model is None:
            raise ObjectCatalogError(f"{canonical}: SDF has no <model>")
        sdf_name = _normalise_name(model.get("name", ""))
        if sdf_name != canonical:
            raise ObjectCatalogError(
                f"{canonical}: SDF model name is {model.get('name')!r}, expected {canonical!r}"
            )

        geometries: list[CollisionGeometry] = []
        for link_index, link in enumerate(model.findall("link")):
            link_pose = _pose_from_sdf(link.findtext("pose"), f"{canonical} link pose")
            for collision_index, collision in enumerate(link.findall("collision")):
                context = f"{canonical} collision {link_index}:{collision_index}"
                collision_pose = _pose_from_sdf(collision.findtext("pose"), f"{context} pose")
                local_pose = _compose(link_pose, collision_pose)
                geometry = collision.find("geometry")
                if geometry is None or len(geometry) != 1:
                    raise ObjectCatalogError(f"{context}: expected exactly one geometry")
                shape = geometry[0]
                if shape.tag == "box":
                    dimensions = _numbers(shape.findtext("size"), 3, f"{context} box size")
                    converted = CollisionGeometry(
                        "primitive", "box", dimensions, None, (1.0, 1.0, 1.0), local_pose
                    )
                elif shape.tag == "sphere":
                    radius = _numbers(shape.findtext("radius"), 1, f"{context} sphere radius")
                    converted = CollisionGeometry(
                        "primitive", "sphere", radius, None, (1.0, 1.0, 1.0), local_pose
                    )
                elif shape.tag == "cylinder":
                    radius = _numbers(shape.findtext("radius"), 1, f"{context} cylinder radius")[0]
                    length = _numbers(shape.findtext("length"), 1, f"{context} cylinder length")[0]
                    converted = CollisionGeometry(
                        "primitive", "cylinder", (length, radius), None,
                        (1.0, 1.0, 1.0), local_pose,
                    )
                elif shape.tag == "mesh":
                    resource = self._mesh_resource((shape.findtext("uri") or "").strip())
                    scale_text = shape.findtext("scale")
                    scale = (
                        (1.0, 1.0, 1.0)
                        if not (scale_text or "").strip()
                        else _numbers(scale_text, 3, f"{context} mesh scale")
                    )
                    converted = CollisionGeometry(
                        "mesh", None, (), resource, scale, local_pose
                    )
                else:
                    raise ObjectCatalogError(f"{context}: unsupported geometry <{shape.tag}>")
                if any(value <= 0.0 for value in (*converted.dimensions, *converted.mesh_scale)):
                    raise ObjectCatalogError(f"{context}: dimensions and scale must be positive")
                geometries.append(converted)
        if not geometries:
            raise ObjectCatalogError(f"{canonical}: SDF contains no collision geometry")
        return ResolvedObject(
            canonical, source_uri, self.pose_reference, tuple(geometries), grasp
        )


def main() -> None:
    parser = argparse.ArgumentParser(description="Resolve one WPR grasp object for MoveIt")
    parser.add_argument("object_name", help="Canonical name or configured alias")
    parser.add_argument("--catalog", type=Path, help="Override catalog.yaml path")
    arguments = parser.parse_args()
    catalog = (
        ObjectCatalog(arguments.catalog)
        if arguments.catalog
        else ObjectCatalog.from_installed_config()
    )
    print(json.dumps(catalog.resolve(arguments.object_name).as_moveit_parameters(), indent=2))


if __name__ == "__main__":
    main()
