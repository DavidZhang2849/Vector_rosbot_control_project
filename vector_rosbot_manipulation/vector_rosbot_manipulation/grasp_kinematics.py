"""Small analytic helpers for OpenMANIPULATOR-X side and top grasps."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Mapping, Sequence

from vector_rosbot_manipulation.object_catalog import (
    ObjectCatalogError,
    collision_geometry_bounds,
)


# Tool pitch (joint2 + joint3 + joint4) that points the end-effector straight
# down, i.e. the top-grasp orientation.
TOP_TOOL_PITCH = math.pi / 2.0


class GraspKinematicsError(ValueError):
    """Raised when a requested grasp pose is outside the arm workspace."""


class ArmReachError(GraspKinematicsError):
    """The target cannot be reached from the current base pose.

    Separated from the other kinematics errors because it is the one failure a
    base re-approach can actually repair: a nearer or better aligned docking
    pose puts the target back inside the workspace.
    """


@dataclass(frozen=True)
class JointSolution:
    joint1: float
    joint2: float
    joint3: float
    joint4: float

    @property
    def values(self) -> tuple[float, float, float, float]:
        return (self.joint1, self.joint2, self.joint3, self.joint4)

    @property
    def tool_pitch(self) -> float:
        return self.joint2 + self.joint3 + self.joint4


@dataclass(frozen=True)
class ArmGeometry:
    """Kinematic constants from the expanded manipulation URDF, in metres."""

    mount_x: float = -0.11
    mount_y: float = 0.0
    # body.xacro triples the joint1 spacer cylinder (0.12 -> 0.36 m) and lifts
    # the whole arm by +0.24 m, so the shoulder is now 0.4159 + 0.24 high.
    shoulder_z: float = 0.6559
    # link3 (joint2 -> joint3) and link4 (joint3 -> joint4) are 1.4x longer
    # than the doubled vendor arm: (0.048, 0.256) -> (0.0672, 0.3584) and
    # 0.248 -> 0.3472.  link5 and the gripper are unchanged, so tool_length and
    # every grasp pose stay the same; only the reach grows.
    upper_x: float = 0.0672
    upper_z: float = 0.3584
    forearm_length: float = 0.3472
    tool_length: float = 0.252
    joint_limit_margin: float = 0.01

    # Limits are taken from open_manipulator_x_description/urdf/body.xacro.
    joint_limits: tuple[tuple[float, float], ...] = (
        (-4.0 * math.pi / 5.0, math.pi),
        (-math.pi / 2.0, math.pi / 2.0),
        (-1.5, 1.4),
        (-1.7, 1.97),
    )

    @property
    def upper_length(self) -> float:
        return math.hypot(self.upper_x, self.upper_z)

    @property
    def upper_angle(self) -> float:
        return math.atan2(self.upper_z, self.upper_x)

    def _within_limits(self, values: Sequence[float]) -> bool:
        return all(
            lower + self.joint_limit_margin <= value <= upper - self.joint_limit_margin
            for value, (lower, upper) in zip(values, self.joint_limits)
        )

    def forward(self, solution: JointSolution) -> tuple[float, float, float]:
        """Return the end-effector position for one analytic solution."""

        q1, q2, q3, q4 = solution.values
        radial = (
            self.upper_x * math.cos(q2)
            + self.upper_z * math.sin(q2)
            + self.forearm_length * math.cos(q2 + q3)
            + self.tool_length * math.cos(q2 + q3 + q4)
        )
        height = (
            -self.upper_x * math.sin(q2)
            + self.upper_z * math.cos(q2)
            - self.forearm_length * math.sin(q2 + q3)
            - self.tool_length * math.sin(q2 + q3 + q4)
        )
        return (
            self.mount_x + radial * math.cos(q1),
            self.mount_y + radial * math.sin(q1),
            self.shoulder_z + height,
        )

    def solve_tool_pitch(
        self,
        position: Sequence[float],
        tool_pitch: float,
        seed: Sequence[float] | None = None,
        context: str = "requested",
    ) -> JointSolution:
        """Solve a radial grasp with the end-effector pitched by ``tool_pitch``.

        ``tool_pitch`` is the sum of joint2..joint4, i.e. the angle of the
        end-effector +X axis measured from horizontal in the radial plane.
        Zero is the side grasp; ``+pi/2`` points the tool straight down, which
        is the top grasp.
        """

        x, y, z = (float(value) for value in position)
        tool_pitch = float(tool_pitch)
        dx, dy = x - self.mount_x, y - self.mount_y
        radial = math.hypot(dx, dy)
        if radial <= 1e-6:
            raise GraspKinematicsError("target lies on the joint1 axis")
        joint1 = math.atan2(dy, dx)
        # The joint4 origin trails the TCP by tool_length along the tool axis.
        wrist_x = radial - self.tool_length * math.cos(tool_pitch)
        wrist_z = z - self.shoulder_z + self.tool_length * math.sin(tool_pitch)
        upper = self.upper_length
        forearm = self.forearm_length
        cosine = (
            wrist_x * wrist_x
            + wrist_z * wrist_z
            - upper * upper
            - forearm * forearm
        ) / (2.0 * upper * forearm)
        if cosine < -1.0 - 1e-9 or cosine > 1.0 + 1e-9:
            raise ArmReachError(f"target is outside {context} arm reach")
        cosine = max(-1.0, min(1.0, cosine))

        candidates: list[JointSolution] = []
        for elbow_delta in (math.acos(cosine), -math.acos(cosine)):
            first_angle = math.atan2(wrist_z, wrist_x) - math.atan2(
                forearm * math.sin(elbow_delta),
                upper + forearm * math.cos(elbow_delta),
            )
            second_angle = first_angle + elbow_delta
            joint2 = self.upper_angle - first_angle
            joint3 = -self.upper_angle - elbow_delta
            joint4 = tool_pitch + second_angle
            candidate = JointSolution(joint1, joint2, joint3, joint4)
            if not self._within_limits(candidate.values):
                continue
            actual = self.forward(candidate)
            if math.dist(actual, (x, y, z)) > 1e-6:
                continue
            if abs(candidate.tool_pitch - tool_pitch) > 1e-9:
                continue
            candidates.append(candidate)

        if not candidates:
            raise ArmReachError(
                f"{context} pose has no solution inside the configured joint limits"
            )
        reference = tuple(seed) if seed is not None else (0.0, -1.0, 0.7, 0.3)
        return min(
            candidates,
            key=lambda candidate: sum(
                (value - reference[index]) ** 2
                for index, value in enumerate(candidate.values)
            ),
        )

    def solve_horizontal(
        self,
        position: Sequence[float],
        seed: Sequence[float] | None = None,
    ) -> JointSolution:
        """Solve a radial grasp whose end-effector +X axis is horizontal."""

        return self.solve_tool_pitch(position, 0.0, seed, context="horizontal")

    def solve_top(
        self,
        position: Sequence[float],
        seed: Sequence[float] | None = None,
    ) -> JointSolution:
        """Solve a top grasp whose end-effector +X axis points straight down."""

        return self.solve_tool_pitch(
            position, TOP_TOOL_PITCH, seed, context="vertical"
        )

    def highest_tool_pitch_pose(
        self,
        position: Sequence[float],
        tool_pitch: float,
        ceiling_z: float,
        sample_step: float,
        limit_margin_z: float,
        seed: Sequence[float] | None = None,
        context: str = "requested",
    ) -> tuple[float, JointSolution]:
        """Find the highest connected pose below the safe ceiling.

        The whole lift keeps the same tool pitch and the same radial position,
        so the object is raised straight up without changing its orientation.
        """

        if sample_step <= 0.0 or limit_margin_z < 0.0:
            raise GraspKinematicsError("lift sampling values must be non-negative")
        start_z = float(position[2])
        if ceiling_z <= start_z:
            raise GraspKinematicsError("lift ceiling is not above the grasp")
        current = self.solve_tool_pitch(position, tool_pitch, seed, context=context)
        best_z = start_z
        first_invalid = ceiling_z
        probe_z = min(start_z + sample_step, ceiling_z)
        while probe_z <= ceiling_z + 1e-9:
            try:
                current = self.solve_tool_pitch(
                    (position[0], position[1], probe_z),
                    tool_pitch,
                    current.values,
                    context=context,
                )
            except GraspKinematicsError:
                first_invalid = probe_z
                break
            best_z = probe_z
            if math.isclose(probe_z, ceiling_z):
                break
            probe_z = min(probe_z + sample_step, ceiling_z)

        if best_z < ceiling_z and first_invalid > best_z:
            low, high = best_z, first_invalid
            for _ in range(20):
                middle = (low + high) / 2.0
                try:
                    current = self.solve_tool_pitch(
                        (position[0], position[1], middle),
                        tool_pitch,
                        current.values,
                        context=context,
                    )
                    low = middle
                except GraspKinematicsError:
                    high = middle
            best_z = low

        safe_z = best_z - limit_margin_z
        if safe_z <= start_z:
            raise GraspKinematicsError("no positive vertical lift is available")
        solution = self.solve_tool_pitch(
            (position[0], position[1], safe_z),
            tool_pitch,
            current.values,
            context=context,
        )
        return safe_z, solution

    def highest_horizontal_pose(
        self,
        position: Sequence[float],
        ceiling_z: float,
        sample_step: float,
        limit_margin_z: float,
        seed: Sequence[float] | None = None,
    ) -> tuple[float, JointSolution]:
        """Find the highest connected horizontal pose below the safe ceiling."""

        return self.highest_tool_pitch_pose(
            position,
            0.0,
            ceiling_z,
            sample_step,
            limit_margin_z,
            seed,
            context="horizontal",
        )

    def highest_top_pose(
        self,
        position: Sequence[float],
        ceiling_z: float,
        sample_step: float,
        limit_margin_z: float,
        seed: Sequence[float] | None = None,
    ) -> tuple[float, JointSolution]:
        """Find the highest connected vertical pose below the safe ceiling."""

        return self.highest_tool_pitch_pose(
            position,
            TOP_TOOL_PITCH,
            ceiling_z,
            sample_step,
            limit_margin_z,
            seed,
            context="vertical",
        )


@dataclass(frozen=True)
class SimpleObjectGeometry:
    primitive: str
    dimensions: tuple[float, ...]
    height: float
    grasp_width: float
    approach_depth: float
    # Collision-centre Z relative to the SDF model origin.  example.world
    # places the model origin on the support surface, while MoveIt needs the
    # primitive centre.
    center_offset_z: float


def simple_object_geometry(resolved_object) -> SimpleObjectGeometry:
    """Return one conservative primitive usable by the minimum grasp routine.

    Native SDF primitives remain unchanged. A collision mesh is reduced to its
    model-frame axis-aligned box solely for MoveIt attachment and reach checks;
    its bounds still come from the original package mesh at runtime.
    """

    if len(resolved_object.geometries) != 1:
        raise GraspKinematicsError("object must contain exactly one collision geometry")
    geometry = resolved_object.geometries[0]
    try:
        bounds = collision_geometry_bounds(geometry)
    except ObjectCatalogError as error:
        raise GraspKinematicsError(str(error)) from error
    x_size, y_size, height = bounds.dimensions
    grasp_width = min(x_size, y_size)
    approach_depth = max(x_size, y_size)

    if geometry.kind == "mesh":
        primitive = "box"
        dimensions = bounds.dimensions
    elif geometry.primitive_type in {"box", "cylinder", "sphere"}:
        primitive = geometry.primitive_type
        dimensions = tuple(geometry.dimensions)
    else:
        raise GraspKinematicsError(
            f"unsupported primitive {geometry.primitive_type!r}"
        )
    return SimpleObjectGeometry(
        primitive,
        dimensions,
        height,
        grasp_width,
        approach_depth,
        bounds.center[2],
    )


def object_center_from_front_surface(
    surface_position: Sequence[float],
    arm_mount_xy: Sequence[float],
    approach_depth: float,
    center_z: float,
) -> tuple[float, float, float]:
    """Convert a visible front-surface point into an upright object centre."""

    surface_x, surface_y = float(surface_position[0]), float(surface_position[1])
    dx = surface_x - float(arm_mount_xy[0])
    dy = surface_y - float(arm_mount_xy[1])
    radial = math.hypot(dx, dy)
    if radial <= 1e-6 or approach_depth <= 0.0:
        raise GraspKinematicsError("detected object has invalid approach geometry")
    offset = approach_depth / 2.0
    return (
        surface_x + offset * dx / radial,
        surface_y + offset * dy / radial,
        float(center_z),
    )


def linear_positions(
    start: Sequence[float], end: Sequence[float], maximum_step: float
) -> tuple[tuple[float, float, float], ...]:
    """Split a Cartesian segment into endpoints no farther than maximum_step."""

    if maximum_step <= 0.0:
        raise GraspKinematicsError("maximum Cartesian step must be positive")
    distance = math.dist(start, end)
    count = max(1, math.ceil(distance / maximum_step))
    return tuple(
        tuple(
            float(start[axis])
            + (float(end[axis]) - float(start[axis])) * index / count
            for axis in range(3)
        )
        for index in range(1, count + 1)
    )


def error_code_names() -> Mapping[int, str]:
    """Return common MoveIt errors without importing ROS messages in unit tests."""

    return {
        1: "SUCCESS",
        -1: "PLANNING_FAILED",
        -2: "INVALID_MOTION_PLAN",
        -3: "MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE",
        -4: "CONTROL_FAILED",
        -6: "TIMED_OUT",
        -10: "START_STATE_IN_COLLISION",
        -12: "GOAL_IN_COLLISION",
        -14: "GOAL_CONSTRAINTS_VIOLATED",
        -15: "INVALID_GROUP_NAME",
        -16: "INVALID_GOAL_CONSTRAINTS",
        -18: "INVALID_LINK_NAME",
        -21: "FRAME_TRANSFORM_FAILURE",
        -23: "ROBOT_STATE_STALE",
        -31: "NO_IK_SOLUTION",
        99999: "FAILURE",
    }
