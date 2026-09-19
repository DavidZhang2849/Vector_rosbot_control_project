"""One-shot YOLO-targeted minimum grasp using MoveIt actions."""

from __future__ import annotations

import copy
from collections import deque
from dataclasses import dataclass
import math
import re
import statistics
import threading
import time
from typing import Callable, Sequence

from action_msgs.msg import GoalStatus
from control_msgs.action import GripperCommand
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    AllowedCollisionEntry,
    AttachedCollisionObject,
    CollisionObject,
    Constraints,
    JointConstraint,
    PlanningScene,
    PlanningSceneComponents,
    RobotState,
)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene, GetStateValidity
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from ros_gz_interfaces.msg import Contacts as GazeboContacts
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer, TransformException, TransformListener
from vector_rosbot_interfaces.msg import DetectedObjectArray

from vector_rosbot_manipulation.grasp_kinematics import (
    ArmGeometry,
    ArmReachError,
    GraspKinematicsError,
    JointSolution,
    error_code_names,
    linear_positions,
    object_center_from_front_surface,
    simple_object_geometry,
)
from vector_rosbot_manipulation.object_catalog import (
    ObjectCatalog,
    ObjectCatalogError,
    grasp_mode,
)
from vector_rosbot_manipulation.planning_scene import MinimalPlanningScene


class PlanningFailure(RuntimeError):
    """The request is invalid or MoveIt cannot produce the complete plan."""


class InsufficientLiftFailure(PlanningFailure):
    """The arm cannot provide the configured vertical lift clearance."""


class ReachabilityFailure(PlanningFailure):
    """A grasp pose is outside the usable arm workspace."""


class ExecutionFailure(RuntimeError):
    """A controller failed after a valid plan had been produced."""


@dataclass(frozen=True)
class PlannedSegment:
    label: str
    trajectory: object


@dataclass(frozen=True)
class TopMotionOption:
    tool_pitch: float
    grasp_target: tuple[float, float, float]
    approach: tuple[JointSolution, ...]
    carry: tuple[JointSolution, ...]
    lift_z: float


@dataclass(frozen=True)
class DetectedTarget:
    tracking_id: str
    confidence: float
    surface_position: tuple[float, float, float]
    object_center: tuple[float, float, float]
    grasp_position: tuple[float, float, float]


@dataclass(frozen=True)
class BaseApproachPose:
    """A collision-clear base pose on the robot's current side of the table."""

    x: float
    y: float
    yaw: float
    table_side: str
    table_clearance: float
    object_distance: float
    translation: float


@dataclass(frozen=True)
class GraspPlan:
    """Everything planned for one grasp cycle at the current base pose."""

    mode: str
    grasp: tuple[float, float, float]
    planned_grasp: tuple[float, float, float]
    approach: tuple[JointSolution, ...]
    expand_plans: list[PlannedSegment]
    approach_plans: list[PlannedSegment]
    carry: tuple[JointSolution, ...]
    fold_plans: list[PlannedSegment]
    lift_z: float


@dataclass(frozen=True)
class GripperMotionResult:
    """Controller result retained for guarded-grasp verification."""

    position: float
    effort: float
    stalled: bool
    reached_goal: bool


def base_clearance_candidates(
    preferred: float,
    minimum: float,
    retry_step: float,
    maximum_retries: int,
) -> list[float]:
    """Return bounded, progressively closer table clearances for reach retry."""

    if preferred <= 0.0 or minimum <= 0.0:
        raise ValueError("base clearances must be positive")
    if minimum > preferred:
        raise ValueError("minimum base clearance cannot exceed preferred clearance")
    if retry_step <= 0.0:
        raise ValueError("base reposition retry step must be positive")
    if maximum_retries < 0:
        raise ValueError("maximum grasp recovery attempts must be non-negative")
    values = [preferred]
    for retry in range(1, maximum_retries + 1):
        candidate = max(minimum, preferred - retry * retry_step)
        if not math.isclose(candidate, values[-1], abs_tol=1e-9):
            values.append(candidate)
        if math.isclose(candidate, minimum, abs_tol=1e-9):
            break
    return values


def effective_lift_requirement(
    configured: float,
    available: float,
    minimum_safe: float,
    adaptive_recovery_enabled: bool,
) -> float:
    """Select a safe lift threshold, lowering it only to real arm capacity."""

    if configured <= 0.0 or minimum_safe <= 0.0:
        raise ValueError("lift requirements must be positive")
    if minimum_safe > configured:
        raise ValueError("minimum safe lift cannot exceed configured lift")
    if available + 1e-6 < minimum_safe:
        raise InsufficientLiftFailure(
            f"available lift {available:.4f} m is below the hard safety minimum "
            f"{minimum_safe:.3f} m"
        )
    if available + 1e-6 < configured:
        if not adaptive_recovery_enabled:
            raise InsufficientLiftFailure(
                f"available lift {available:.4f} m is below the required "
                f"{configured:.3f} m"
            )
        return available
    return configured


def contacting_target_fingers(
    contacts, target_id: str, finger_links: Sequence[str]
) -> set[str]:
    """Return finger links whose collision mesh touches the target model."""

    fingers = set(finger_links)
    touching = set()
    for contact in contacts:
        pair = {contact.contact_body_1, contact.contact_body_2}
        if target_id not in pair:
            continue
        touching.update(pair & fingers)
    return touching


def grasp_is_verified(
    result: GripperMotionResult,
    contact_links: set[str],
    required_finger_links: Sequence[str],
    *,
    position_stable: bool,
    pressure_target: float,
    measured_effort: float,
    minimum_pressure_error: float,
    minimum_holding_effort: float,
) -> bool:
    """Verify sustained contact after commanding model-derived squeeze.

    The controller's ``stalled`` flag is useful diagnostic information, but it
    is not sufficient on its own: hardware and simulation can report it at
    slightly different times.  The caller therefore supplies a stability
    result computed from measured joint positions while both fingers remain in
    contact with the requested target.
    """

    controller_succeeded = result.stalled or result.reached_goal
    pressure_applied = gripper_pressure_is_applied(
        result.position,
        pressure_target,
        measured_effort,
        minimum_pressure_error,
        minimum_holding_effort,
    )
    return (
        controller_succeeded
        and position_stable
        and pressure_applied
        and set(required_finger_links).issubset(contact_links)
    )


def gripper_pressure_is_applied(
    measured_position: float,
    pressure_target: float,
    measured_effort: float,
    minimum_pressure_error: float,
    minimum_holding_effort: float,
) -> bool:
    """Return true only while the position loop is physically loaded.

    A stalled action result alone does not prove that the jaws still squeeze
    the object.  A loaded position controller has both a remaining closing
    error (the object blocks the requested target) and non-trivial measured
    joint effort.  Requiring both prevents a reached, unloaded setpoint from
    being mistaken for grasp pressure.
    """

    if minimum_pressure_error < 0.0 or minimum_holding_effort < 0.0:
        raise ValueError("pressure thresholds must be non-negative")
    return (
        math.isfinite(measured_position)
        and math.isfinite(pressure_target)
        and math.isfinite(measured_effort)
        and measured_position - pressure_target >= minimum_pressure_error
        and abs(measured_effort) >= minimum_holding_effort
    )


def gripper_position_is_stable(
    samples: Sequence[tuple[float, float]],
    minimum_duration: float,
    position_tolerance: float,
) -> bool:
    """Return true when measured closure has stopped for the whole window."""

    if len(samples) < 2:
        return False
    if samples[-1][0] - samples[0][0] < minimum_duration:
        return False
    positions = [position for unused_stamp, position in samples]
    return max(positions) - min(positions) <= position_tolerance


def model_gripper_contact_position(
    grasp_width: float, zero_position_half_gap: float
) -> float:
    """Convert model width to one prismatic finger's contact position.

    Both fingers use the same joint value and move symmetrically, so the
    object radius is compared with the inner-face half-gap at joint zero.
    """

    if grasp_width <= 0.0 or zero_position_half_gap < 0.0:
        raise ValueError("grasp width must be positive and half-gap non-negative")
    return grasp_width / 2.0 - zero_position_half_gap


def model_gripper_pressure_target(
    expected_contact_position: float,
    observed_contact_position: float,
    pressure_travel: float,
    deepest_search_position: float,
) -> float:
    """Choose a loaded target after contact using decreasing-close joints.

    The model-derived contact position is the minimum required closure.  An
    early mesh contact must not stop before that position.  The target then
    continues inward by ``pressure_travel``, bounded only by the deepest safe
    position derived from the same object's geometry.
    """

    if pressure_travel <= 0.0:
        raise ValueError("pressure travel must be positive")
    if deepest_search_position > expected_contact_position:
        raise ValueError(
            "deepest search position must not be more open than contact"
        )
    return max(
        deepest_search_position,
        min(
            expected_contact_position,
            observed_contact_position - pressure_travel,
        ),
    )


class GripperPressureHold:
    """Re-assert the verified squeeze until the grasp cycle ends.

    A single ``GripperCommand`` is only a position request: once the controller
    reports the goal reached or stalled, nothing keeps re-applying the holding
    effort, so the fingers can relax during a long lift and the object drops.
    This helper re-sends the verified pressure target at a fixed period for as
    long as the cycle runs, and never stops on its own before ``stop``.
    """

    def __init__(
        self,
        position: float,
        max_effort: float,
        period: float,
        send: Callable[[float, float], None],
        on_error: Callable[[Exception], None] | None = None,
    ) -> None:
        if not math.isfinite(position) or not math.isfinite(max_effort):
            raise ValueError("pressure hold target must be finite")
        if max_effort <= 0.0:
            raise ValueError("pressure hold effort must be positive")
        if period <= 0.0:
            raise ValueError("pressure hold period must be positive")
        self.position = float(position)
        self.max_effort = float(max_effort)
        self.period = float(period)
        self.resends = 0
        self.failures = 0
        self._send = send
        self._on_error = on_error
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        if self._thread is not None:
            return
        self._stop.clear()
        self._thread = threading.Thread(
            target=self._run, name="gripper-pressure-hold", daemon=True
        )
        self._thread.start()

    def stop(self) -> bool:
        """Stop re-sending; return False if the worker outlived the join."""

        self._stop.set()
        thread = self._thread
        self._thread = None
        if thread is None:
            return True
        thread.join(timeout=max(2.0, self.period * 4.0))
        return not thread.is_alive()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                self._send(self.position, self.max_effort)
            except Exception as error:  # noqa: BLE001 - keep squeezing regardless
                self.failures += 1
                callback = self._on_error
                if callback is not None:
                    try:
                        callback(error)
                    except Exception:  # noqa: BLE001 - reporting must not stop the hold
                        pass
            else:
                self.resends += 1
            if self._stop.is_set():
                return
            self._stop.wait(self.period)


def planned_trajectory_seconds(trajectory) -> float:
    """Return the planned duration of a MoveIt trajectory in seconds."""

    points = trajectory.joint_trajectory.points
    if not points:
        return 0.0
    duration = points[-1].time_from_start
    return max(
        0.0, float(duration.sec) + float(duration.nanosec) * 1e-9
    )


def execution_timeout(
    stage_timeout: float, planned_seconds: float, scale: float
) -> float:
    """Bound a trajectory execution without cancelling slow planned motion.

    The arm runs at 10 % velocity scaling, so a lift-and-return trajectory can
    legitimately be planned longer than ``stage_timeout``.  Cancelling such a
    goal halfway would drop the object, so the deadline is never shorter than
    the trajectory's own planned duration scaled by a safety factor.
    """

    if scale < 1.0:
        raise ValueError("execution timeout scale must be at least 1.0")
    return max(float(stage_timeout), float(planned_seconds) * float(scale))


def reach_or_planning_failure(error: GraspKinematicsError) -> PlanningFailure:
    """Classify a kinematics failure for the base re-approach recovery.

    Only a genuine reach shortfall can be repaired by backing off and docking
    again; an invalid step size or an unusable object model must stay a plain
    planning failure so it is reported instead of driving the base around.
    """

    if isinstance(error, ArmReachError):
        return ReachabilityFailure(str(error))
    return PlanningFailure(str(error))


def waypoint_goal(
    frame_id: str, position: Sequence[float], orientation: Sequence[float]
) -> NavigateToPose.Goal:
    """Build the NavigateToPose goal for one recorded waypoint pose.

    The exact recorded orientation is used, so a recovered pose matches what
    the waypoint route would have commanded.
    """

    goal = NavigateToPose.Goal()
    goal.pose = PoseStamped()
    goal.pose.header.frame_id = frame_id
    goal.pose.pose.position.x = float(position[0])
    goal.pose.pose.position.y = float(position[1])
    goal.pose.pose.position.z = float(position[2])
    goal.pose.pose.orientation.x = float(orientation[0])
    goal.pose.pose.orientation.y = float(orientation[1])
    goal.pose.pose.orientation.z = float(orientation[2])
    goal.pose.pose.orientation.w = float(orientation[3])
    return goal


def gazebo_collision_matches_model(collision_name: str, model_name: str) -> bool:
    """Match a scoped Gazebo collision to one canonical model instance."""

    target = re.sub(r"[^a-z0-9]+", "_", model_name.lower()).strip("_")
    for component in re.split(r"::|/", collision_name):
        normalized = re.sub(
            r"[^a-z0-9]+", "_", component.lower()
        ).strip("_")
        if normalized == target:
            return True
        if normalized.startswith(f"{target}_clone_"):
            return True
        if re.fullmatch(rf"{re.escape(target)}_[0-9]+", normalized):
            return True
    return False


def _wrapped_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _yaw_from_quaternion(quaternion: Sequence[float]) -> float:
    x, y, z, w = quaternion
    return math.atan2(
        2.0 * (w * z + x * y),
        1.0 - 2.0 * (y * y + z * z),
    )


def table_approach_pose(
    table_center: Sequence[float],
    table_yaw: float,
    table_dimensions: Sequence[float],
    object_position: Sequence[float],
    current_base: Sequence[float],
    table_clearance: float,
) -> BaseApproachPose:
    """Place the base opposite the object without changing table sides.

    The final dining waypoint establishes which face of the table the object
    is assumed to face.  Keeping that face avoids invalidating the catalogue's
    front-surface depth correction.  The base slides along the same edge until
    its forward axis passes through the selected object, while its centre
    remains ``table_clearance`` outside the tabletop footprint.
    """

    if len(table_center) < 2 or len(table_dimensions) < 2:
        raise ValueError("table centre and dimensions must be two-dimensional")
    if len(object_position) < 2 or len(current_base) < 3:
        raise ValueError("object and current-base positions are incomplete")
    size_x, size_y = (float(value) for value in table_dimensions[:2])
    if size_x <= 0.0 or size_y <= 0.0 or table_clearance <= 0.0:
        raise ValueError("table dimensions and clearance must be positive")
    values = (
        *table_center[:2],
        table_yaw,
        *object_position[:2],
        *current_base[:3],
        table_clearance,
    )
    if not all(math.isfinite(float(value)) for value in values):
        raise ValueError("table approach inputs must be finite")

    center_x, center_y = (float(value) for value in table_center[:2])
    cosine = math.cos(table_yaw)
    sine = math.sin(table_yaw)

    def to_local(point):
        dx = float(point[0]) - center_x
        dy = float(point[1]) - center_y
        return (cosine * dx + sine * dy, -sine * dx + cosine * dy)

    def to_world(point):
        return (
            center_x + cosine * point[0] - sine * point[1],
            center_y + sine * point[0] + cosine * point[1],
        )

    object_local = to_local(object_position)
    base_local = to_local(current_base)
    half_x, half_y = size_x / 2.0, size_y / 2.0

    # Pick the finite table edge nearest the final dining waypoint.  Distance
    # is measured to each edge segment, rather than to its infinite line, so a
    # waypoint near a corner still selects the physically nearest face.
    edge_points = {
        "x+": (half_x, max(-half_y, min(half_y, base_local[1]))),
        "x-": (-half_x, max(-half_y, min(half_y, base_local[1]))),
        "y+": (max(-half_x, min(half_x, base_local[0])), half_y),
        "y-": (max(-half_x, min(half_x, base_local[0])), -half_y),
    }
    side = min(
        edge_points,
        key=lambda name: math.dist(base_local, edge_points[name]),
    )
    if side == "x+":
        goal_local = (
            half_x + table_clearance,
            max(-half_y, min(half_y, object_local[1])),
        )
    elif side == "x-":
        goal_local = (
            -half_x - table_clearance,
            max(-half_y, min(half_y, object_local[1])),
        )
    elif side == "y+":
        goal_local = (
            max(-half_x, min(half_x, object_local[0])),
            half_y + table_clearance,
        )
    else:
        goal_local = (
            max(-half_x, min(half_x, object_local[0])),
            -half_y - table_clearance,
        )

    goal_x, goal_y = to_world(goal_local)
    object_x, object_y = (float(value) for value in object_position[:2])
    yaw = math.atan2(object_y - goal_y, object_x - goal_x)
    return BaseApproachPose(
        x=goal_x,
        y=goal_y,
        yaw=yaw,
        table_side=side,
        table_clearance=table_clearance,
        object_distance=math.hypot(object_x - goal_x, object_y - goal_y),
        translation=math.hypot(
            goal_x - float(current_base[0]),
            goal_y - float(current_base[1]),
        ),
    )


def _multiply_quaternions(
    left: Sequence[float], right: Sequence[float]
) -> tuple[float, float, float, float]:
    lx, ly, lz, lw = left
    rx, ry, rz, rw = right
    return (
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
        lw * rw - lx * rx - ly * ry - lz * rz,
    )


def _rotate(
    vector: Sequence[float], quaternion: Sequence[float]
) -> tuple[float, float, float]:
    x, y, z = vector
    qx, qy, qz, qw = quaternion
    tx = 2.0 * (qy * z - qz * y)
    ty = 2.0 * (qz * x - qx * z)
    tz = 2.0 * (qx * y - qy * x)
    return (
        x + qw * tx + qy * tz - qz * ty,
        y + qw * ty + qz * tx - qx * tz,
        z + qw * tz + qx * ty - qy * tx,
    )


def _pose_tuple(pose: Pose) -> tuple[tuple[float, ...], tuple[float, ...]]:
    return (
        (pose.position.x, pose.position.y, pose.position.z),
        (
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        ),
    )


def _transform_pose(pose: Pose, transform) -> Pose:
    position, orientation = _pose_tuple(pose)
    transform_q = (
        transform.rotation.x,
        transform.rotation.y,
        transform.rotation.z,
        transform.rotation.w,
    )
    rotated = _rotate(position, transform_q)
    result = Pose()
    result.position.x = rotated[0] + transform.translation.x
    result.position.y = rotated[1] + transform.translation.y
    result.position.z = rotated[2] + transform.translation.z
    (
        result.orientation.x,
        result.orientation.y,
        result.orientation.z,
        result.orientation.w,
    ) = _multiply_quaternions(transform_q, orientation)
    return result


def with_allowed_collision_pair(matrix, first: str, second: str):
    """Copy an ACM and add one pair without losing its SRDF-derived entries."""

    result = copy.deepcopy(matrix)
    for name in (first, second):
        if name in result.entry_names:
            continue
        previous_size = len(result.entry_names)
        result.entry_names.append(name)
        for entry in result.entry_values:
            entry.enabled.append(False)
        result.entry_values.append(
            AllowedCollisionEntry(enabled=[False] * (previous_size + 1))
        )
    first_index = result.entry_names.index(first)
    second_index = result.entry_names.index(second)
    result.entry_values[first_index].enabled[second_index] = True
    result.entry_values[second_index].enabled[first_index] = True
    return result


class ManualMinimalPick(Node):
    """Plan and optionally execute one minimum tabletop grasp, then exit."""

    JOINT_NAMES = ("joint1", "joint2", "joint3", "joint4")
    GRIPPER_JOINT_NAME = "gripper_left_joint"
    GRIPPER_CONTACT_LINKS = ("gripper_left_link", "gripper_right_link")

    def __init__(self) -> None:
        super().__init__("manual_minimal_pick")
        self._declare_parameters()
        self.planning_group = str(self.get_parameter("planning_group").value)
        self.planning_frame = str(self.get_parameter("planning_frame").value)
        self.end_effector_link = str(self.get_parameter("end_effector_link").value)
        self.execute_enabled = bool(self.get_parameter("execute").value)
        self.error_names = error_code_names()

        self.move_client = ActionClient(
            self, MoveGroup, str(self.get_parameter("move_action").value)
        )
        self.execute_client = ActionClient(
            self,
            ExecuteTrajectory,
            str(self.get_parameter("execute_action").value),
        )
        self.gripper_client = ActionClient(
            self,
            GripperCommand,
            str(self.get_parameter("gripper_action").value),
        )
        self.navigate_client = ActionClient(
            self,
            NavigateToPose,
            str(self.get_parameter("navigate_action").value),
        )
        self.scene_client = self.create_client(
            ApplyPlanningScene,
            str(self.get_parameter("apply_scene_service").value),
        )
        self.get_scene_client = self.create_client(
            GetPlanningScene,
            str(self.get_parameter("get_scene_service").value),
        )
        self.state_validity_client = self.create_client(
            GetStateValidity,
            str(self.get_parameter("state_validity_service").value),
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)

        self._joint_positions: dict[str, float] = {}
        self._gripper_joint_sample_sequence = 0
        self._gripper_joint_received_at = 0.0
        self._gripper_joint_effort: float | None = None
        self._gripper_joint_effort_received_at = 0.0
        self._gazebo_contact_lock = threading.Lock()
        self._gazebo_contact_hits: dict[
            str, dict[str, tuple[float, float]]
        ] = {
            link: {} for link in self.GRIPPER_CONTACT_LINKS
        }
        self._gazebo_target_model_name: str | None = None
        self._gripper_hold_position: float | None = None
        self._gripper_pressure_hold: GripperPressureHold | None = None
        self._odom_speed: tuple[float, float, float] | None = None
        self._odom_received_at = 0.0
        self._detection_condition = threading.Condition()
        self._detection_messages: list[DetectedObjectArray] = []
        self.create_subscription(
            JointState,
            str(self.get_parameter("joint_state_topic").value),
            self._on_joint_state,
            20,
        )
        self.create_subscription(
            Odometry,
            str(self.get_parameter("odom_topic").value),
            self._on_odometry,
            20,
        )
        self.create_subscription(
            DetectedObjectArray,
            str(self.get_parameter("detections_topic").value),
            self._on_detections,
            10,
        )
        contact_topics = {
            "gripper_left_link": str(
                self.get_parameter("gripper_left_contact_topic").value
            ),
            "gripper_right_link": str(
                self.get_parameter("gripper_right_contact_topic").value
            ),
        }
        self._gazebo_contact_topics = contact_topics
        self._gazebo_contact_subscriptions = [
            self.create_subscription(
                GazeboContacts,
                topic,
                lambda message, finger_link=finger_link: (
                    self._on_gazebo_contacts(message, finger_link)
                ),
                50,
            )
            for finger_link, topic in contact_topics.items()
        ]
        self._table: CollisionObject | None = None
        self._table_added = False
        self._target: CollisionObject | None = None
        self._target_world_added = False
        self._target_attached = False
        self._arm_motion_started = False
        self._fold_completed = False
        # Tool pitch actually selected for a top grasp, in radians.
        self._tool_pitch_used: float | None = None
        # Mode-specific TCP target after table-clearance compensation.
        self._grasp_target_used: tuple[float, float, float] | None = None

    def _declare_parameters(self) -> None:
        values = {
            "object_name": "",
            "execute": False,
            "detections_topic": "/vector/perception/detections_3d",
            "detection_timeout": 8.0,
            "minimum_detection_confidence": 0.65,
            "minimum_detection_samples": 3,
            "detection_consistency_tolerance": 0.04,
            "detection_surface_height_tolerance": 0.08,
            "detection_pose_reference": "front_surface",
            "planning_group": "manipulator",
            "planning_frame": "base_link",
            "end_effector_link": "end_effector_link",
            "move_action": "/move_action",
            "execute_action": "/execute_trajectory",
            "gripper_action": "/gripper_controller/gripper_cmd",
            "apply_scene_service": "/apply_planning_scene",
            "get_scene_service": "/get_planning_scene",
            "state_validity_service": "/check_state_validity",
            "joint_state_topic": "/joint_states",
            "odom_topic": "/odometry/wheels",
            # After the final dining waypoint, align the still-folded base with
            # the selected object before expanding the arm.  The 0.50 m centre
            # clearance exceeds Nav2's 0.40 m robot radius + 0.05 m footprint
            # padding and leaves additional room for the camera mast/body.
            "base_reposition_enabled": True,
            "navigate_action": "/navigate_to_pose",
            "base_reposition_frame": "map",
            "base_reposition_table_clearance": 0.50,
            # If the preferred pose is outside arm reach, retry a few closer
            # poses but never cross the independently configured safe floor.
            "base_reposition_min_table_clearance": 0.46,
            "base_reposition_retry_step": 0.02,
            "grasp_max_recovery_attempts": 3,
            # The docked pose can still leave the refreshed target out of the
            # arm workspace ("outside horizontal arm reach").  Each recovery
            # backs straight off this far, then approaches the object again
            # with the next closer clearance, until the grasp plans.
            "grasp_reach_recovery_attempts": 2,
            "grasp_reach_backoff_distance": 0.15,
            "base_reposition_max_translation": 0.80,
            "base_reposition_translation_tolerance": 0.05,
            "base_reposition_yaw_tolerance": math.radians(5.0),
            # 20 deg off the base axis.  A smaller oblique view is handled by
            # joint1 and must not cost a base move; beyond this the catalogue's
            # front-surface assumption and the table-edge clearance degrade, so
            # the aligning secondary positioning runs before the first plan.
            "base_reposition_align_yaw_threshold": math.radians(20.0),
            "base_reposition_timeout": 60.0,
            # Manual recovery drives back to a recorded waypoint, which can be
            # farther away than a local docking pose.
            "recovery_navigate_timeout": 120.0,
            "require_base_stopped": True,
            "base_stop_linear_tolerance": 0.01,
            "base_stop_angular_tolerance": 0.02,
            "base_stop_settle_time": 0.5,
            "server_timeout": 10.0,
            "state_timeout": 5.0,
            "stage_timeout": 30.0,
            "planning_attempts": 3,
            "planning_timeout": 5.0,
            "velocity_scaling": 0.10,
            "acceleration_scaling": 0.10,
            "joint_goal_tolerance": 0.01,
            # Radians. Expanded is the previous Home/grasp-ready pose. Folded
            # is (joint1, joint2, joint3, joint4) = (0, -84, 80, 28) degrees.
            "expanded_joint_positions": [0.0, -1.0, 0.7, 0.3],
            "folded_joint_positions": [
                math.radians(0.0),
                math.radians(-84.0),
                math.radians(80.0),
                math.radians(28.0),
            ],
            "approach_distance": 0.06,
            "cartesian_step": 0.02,
            # Top grasps approach along the tool axis from the robot's upper
            # side.  The pre-grasp is pushed back along that axis far enough to
            # start at least this clearance above the object top.
            "top_approach_clearance": 0.02,
            # Conservative open-gripper collision envelope relative to the
            # TCP, derived from the current doubled gripper STL dimensions.
            "top_gripper_forward_overhang": 0.042,
            "top_gripper_half_height": 0.058,
            "top_table_clearance": 0.005,
            # Radians.  Tool pitch above the horizontal, i.e. how steeply the
            # gripper comes down: 40 deg is the shallowest (most side-like)
            # approach and 60 deg the steepest.  The planner tries the steepest
            # angle first and steps down until the whole approach and lift fit
            # inside the arm workspace, so tall objects end up at a shallower
            # angle than flat ones.  The range is capped at 60 deg so that the
            # open jaws always come in from the side above the object; a
            # vertical tool can only reach the tabletop near the robot (see
            # test_vertical_tool_reach_stops_short_of_the_far_tabletop).
            # Setting both values equal fixes one angle.
            "top_grasp_min_tool_pitch": math.radians(40.0),
            "top_grasp_max_tool_pitch": math.radians(60.0),
            "lift_ceiling_z": 1.10,
            "lift_sample_step": 0.01,
            "lift_limit_margin_z": 0.01,
            "minimum_lift_distance": 0.05,
            # A kinematically valid lift below the preferred distance may be
            # accepted down to this hard floor.  The trajectory still rises to
            # the maximum safe pose; only the rejection threshold is adapted.
            "adaptive_grasp_recovery_enabled": True,
            "minimum_safe_lift_distance": 0.01,
            "table_xy_tolerance": 0.03,
            "minimum_grasp_height_above_table": 0.025,
            "maximum_grasp_width": 0.14,
            "gripper_open_position": 0.038,
            # Command the real lower limit. Contact with an object must stop
            # the fingers before this position and produce a controller stall.
            "gripper_closed_position": -0.020,
            "gripper_max_effort": 5.0,
            "gripper_contact_poll_period": 0.05,
            # Gazebo contact sensors are authoritative in simulation.  Set
            # false on real hardware to retain the MoveIt collision fallback.
            "gripper_require_gazebo_contacts": True,
            "gripper_left_contact_topic": "/vector/gripper/left_contacts",
            "gripper_right_contact_topic": "/vector/gripper/right_contacts",
            "gripper_gazebo_contact_max_age": 0.20,
            # Close in small increments so simulation and hardware share a
            # bounded average closing speed even though the action exposes no
            # velocity field.  The dxl5 profile separately limits peak speed
            # on real hardware.
            "gripper_close_step": 0.002,
            "gripper_close_step_pause": 0.08,
            # After both fingers first touch, keep commanding a smaller target
            # and prove that measured position no longer changes before lift.
            "gripper_post_contact_hold_time": 1.20,
            "gripper_post_contact_timeout": 8.0,
            "gripper_stability_window": 0.50,
            "gripper_position_stability_tolerance": 0.0002,
            # Sustained squeeze must leave at least 0.5 mm of closing error and
            # produce at least 1 N of measured prismatic-joint effort.  This is
            # the physical-pressure check; the GripperCommand result's effort
            # field is only the requested maximum and is not used as evidence.
            "gripper_minimum_pressure_error": 0.0005,
            "gripper_minimum_holding_effort": 1.0,
            # Verified squeeze is re-commanded for the whole lift/return cycle.
            # A GripperCommand only requests a position; without this hold the
            # controller can stop applying effort mid-carry and drop the load.
            "gripper_pressure_hold_enabled": True,
            "gripper_pressure_hold_period": 0.20,
            # Trajectory execution is bounded by stage_timeout, but never by
            # less than the planned duration times this factor: at 10 %
            # velocity scaling a lift/return plan can take longer than the
            # stage timeout and must still be allowed to finish.
            "execution_timeout_scale": 2.0,
            # At the actual end_effector/TCP cross-section, the doubled
            # fingers' inner pads are approximately centred on their joints.
            # The q=0 half-gap is therefore the 42 mm joint-origin offset.
            # The old 17.7 mm value used a global STL bound near the palm and
            # stopped model-based search well before fingertip contact.
            "gripper_zero_position_half_gap": 0.0420,
            # Search at most 6 mm past predicted contact to absorb perception
            # and mesh-bound error, then squeeze 3 mm past first two-sided
            # physical contact and retain that command throughout carry.
            "gripper_model_contact_search_travel": 0.006,
            "gripper_pressure_travel": 0.003,
            "arm_mount_x": -0.11,
            "arm_mount_y": 0.0,
            # body.xacro raises every arm joint by +0.24 m after the joint1
            # spacer cylinder was tripled (0.12 -> 0.36 m).
            "arm_shoulder_z": 0.6559,
            # link3 (joint2 -> joint3) is (upper_x, upper_z) long and link4
            # (joint3 -> joint4) is arm_forearm_length long.  The current arm
            # stretches both by 1.4: (0.048, 0.256) -> (0.0672, 0.3584) and
            # 0.248 -> 0.3472.  link5 and the gripper are unchanged, so
            # arm_tool_length stays at the vendor 0.252.  Keep these in step
            # with open_manipulator_x_description/urdf/body.xacro;
            # arm_model_tolerance below checks them against TF at runtime.
            "arm_upper_x": 0.0672,
            "arm_upper_z": 0.3584,
            "arm_forearm_length": 0.3472,
            "arm_tool_length": 0.252,
            # Metres.  Maximum allowed distance between the analytic TCP and
            # the end_effector_link TF before planning is refused.
            "arm_model_tolerance": 0.01,
            "joint_limit_margin": 0.01,
        }
        for name, value in values.items():
            self.declare_parameter(name, value)

    def _on_joint_state(self, message: JointState) -> None:
        now = time.monotonic()
        for index, (name, position) in enumerate(
            zip(message.name, message.position)
        ):
            self._joint_positions[name] = float(position)
            if name == self.GRIPPER_JOINT_NAME:
                self._gripper_joint_sample_sequence += 1
                self._gripper_joint_received_at = now
                if index < len(message.effort):
                    effort = float(message.effort[index])
                    if math.isfinite(effort):
                        self._gripper_joint_effort = effort
                        self._gripper_joint_effort_received_at = now

    def _on_gazebo_contacts(
        self, message: GazeboContacts, finger_link: str
    ) -> None:
        """Cache recent physical contacts reported by one Gazebo finger."""

        now = time.monotonic()
        observed: dict[str, tuple[float, float]] = {}
        for contact in message.contacts:
            first = contact.collision1.name
            second = contact.collision2.name
            if finger_link in first:
                other = second
            elif finger_link in second:
                other = first
            else:
                continue
            maximum_depth = max(contact.depths, default=0.0)
            observed[other] = (
                now,
                max(maximum_depth, observed.get(other, (0.0, 0.0))[1]),
            )

        with self._gazebo_contact_lock:
            hits = self._gazebo_contact_hits[finger_link]
            hits.update(observed)
            # Bound cache growth while retaining a short dropout allowance.
            stale_before = now - 2.0
            for collision, (stamp, unused_depth) in list(hits.items()):
                if stamp < stale_before:
                    del hits[collision]

    def _gazebo_target_finger_contacts(
        self,
    ) -> tuple[set[str], dict[str, float]]:
        """Return fingers physically touching the requested Gazebo model."""

        if not self._gazebo_target_model_name:
            raise ExecutionFailure(
                "cannot verify Gazebo contact without a target model name"
            )
        maximum_age = float(
            self.get_parameter("gripper_gazebo_contact_max_age").value
        )
        if maximum_age <= 0.0:
            raise ExecutionFailure(
                "gripper_gazebo_contact_max_age must be positive"
            )
        now = time.monotonic()
        touching = set()
        depths: dict[str, float] = {}
        with self._gazebo_contact_lock:
            for finger_link, collisions in self._gazebo_contact_hits.items():
                matching_depths = [
                    depth
                    for collision, (stamp, depth) in collisions.items()
                    if now - stamp <= maximum_age
                    and gazebo_collision_matches_model(
                        collision, self._gazebo_target_model_name
                    )
                ]
                if matching_depths:
                    touching.add(finger_link)
                    depths[finger_link] = max(matching_depths)
        return touching, depths

    def _on_odometry(self, message: Odometry) -> None:
        twist = message.twist.twist
        self._odom_speed = (twist.linear.x, twist.linear.y, twist.angular.z)
        self._odom_received_at = time.monotonic()

    def _on_detections(self, message: DetectedObjectArray) -> None:
        with self._detection_condition:
            self._detection_messages.append(message)
            del self._detection_messages[:-20]
            self._detection_condition.notify_all()

    @staticmethod
    def _wait_future(future, timeout: float, context: str):
        completed = threading.Event()
        future.add_done_callback(lambda unused: completed.set())
        if not completed.wait(timeout):
            raise PlanningFailure(f"{context} timed out after {timeout:.1f} seconds")
        exception = future.exception()
        if exception is not None:
            raise PlanningFailure(f"{context} failed: {exception}")
        return future.result()

    def _wait_for_interfaces(self) -> None:
        timeout = float(self.get_parameter("server_timeout").value)
        action_interfaces = [
            (self.move_client, "MoveIt /move_action"),
        ]
        if self.execute_enabled:
            action_interfaces.extend([
                (self.execute_client, "MoveIt /execute_trajectory"),
                (self.gripper_client, "gripper action"),
            ])
        for client, name in action_interfaces:
            if not client.wait_for_server(timeout_sec=timeout):
                raise PlanningFailure(f"{name} is unavailable")
        if not self.scene_client.wait_for_service(timeout_sec=timeout):
            raise PlanningFailure("MoveIt /apply_planning_scene is unavailable")
        if not self.get_scene_client.wait_for_service(timeout_sec=timeout):
            raise PlanningFailure("MoveIt /get_planning_scene is unavailable")
        if self.execute_enabled and not self.state_validity_client.wait_for_service(
            timeout_sec=timeout
        ):
            raise PlanningFailure("MoveIt /check_state_validity is unavailable")
        if self.execute_enabled and bool(
            self.get_parameter("gripper_require_gazebo_contacts").value
        ):
            deadline = time.monotonic() + timeout
            missing_topics = list(self._gazebo_contact_topics.values())
            while time.monotonic() < deadline:
                missing_topics = [
                    topic
                    for topic in self._gazebo_contact_topics.values()
                    if self.count_publishers(topic) == 0
                ]
                if not missing_topics:
                    break
                time.sleep(0.05)
            if missing_topics:
                raise PlanningFailure(
                    "Gazebo gripper contact bridges are unavailable: "
                    + ", ".join(missing_topics)
                    + "; restart vector_rosbot_simulation after rebuilding"
                )

    def _wait_for_current_joints(self) -> tuple[float, ...]:
        deadline = time.monotonic() + float(self.get_parameter("state_timeout").value)
        while time.monotonic() < deadline:
            if all(name in self._joint_positions for name in self.JOINT_NAMES):
                return tuple(self._joint_positions[name] for name in self.JOINT_NAMES)
            time.sleep(0.02)
        raise PlanningFailure("current manipulator joint state is unavailable")

    def _wait_for_gripper_joint(self) -> float:
        deadline = time.monotonic() + float(self.get_parameter("state_timeout").value)
        while time.monotonic() < deadline:
            position = self._joint_positions.get(self.GRIPPER_JOINT_NAME)
            if position is not None:
                return position
            time.sleep(0.02)
        raise PlanningFailure("current gripper joint state is unavailable")

    def _wait_for_stopped_base(self) -> None:
        if not bool(self.get_parameter("require_base_stopped").value):
            return
        linear_limit = float(
            self.get_parameter("base_stop_linear_tolerance").value
        )
        angular_limit = float(
            self.get_parameter("base_stop_angular_tolerance").value
        )
        settle_time = float(self.get_parameter("base_stop_settle_time").value)
        timeout = float(self.get_parameter("state_timeout").value)
        deadline = time.monotonic() + timeout
        stopped_since = None
        while time.monotonic() < deadline:
            speed = self._odom_speed
            fresh = time.monotonic() - self._odom_received_at < 0.5
            stopped = (
                fresh
                and speed is not None
                and math.hypot(speed[0], speed[1]) <= linear_limit
                and abs(speed[2]) <= angular_limit
            )
            if stopped:
                if stopped_since is None:
                    stopped_since = time.monotonic()
                if time.monotonic() - stopped_since >= settle_time:
                    return
            else:
                stopped_since = None
            time.sleep(0.02)
        raise PlanningFailure("base is moving or fresh odometry is unavailable")

    def _lookup_transform_between(
        self, target_frame: str, source_frame: str, stamp=None, timeout=None
    ):
        if source_frame == target_frame:
            return None
        wait_timeout = (
            float(self.get_parameter("state_timeout").value)
            if timeout is None
            else float(timeout)
        )
        query_time = Time()
        if stamp is not None and (stamp.sec != 0 or stamp.nanosec != 0):
            query_time = Time.from_msg(stamp)
        deadline = time.monotonic() + wait_timeout
        last_error = None
        while time.monotonic() < deadline:
            try:
                return self.tf_buffer.lookup_transform(
                    target_frame,
                    source_frame,
                    query_time,
                    timeout=Duration(seconds=0.1),
                ).transform
            except TransformException as error:
                last_error = error
                time.sleep(0.02)
        raise PlanningFailure(
            f"cannot transform {source_frame} to {target_frame}: {last_error}"
        )

    def _lookup_transform(self, source_frame: str, stamp=None, timeout=None):
        return self._lookup_transform_between(
            self.planning_frame, source_frame, stamp, timeout
        )

    def _table_collision_in_frame(self, target_frame: str) -> CollisionObject:
        scene = MinimalPlanningScene.from_installed_config()
        objects = scene.collision_objects_for_region("dining_table_approach")
        if len(objects) != 1:
            raise PlanningFailure("minimal scene does not define exactly one dining table")
        table = copy.deepcopy(objects[0])
        transform = self._lookup_transform_between(
            target_frame, table.header.frame_id
        )
        if transform is not None:
            table.primitive_poses = [
                _transform_pose(pose, transform) for pose in table.primitive_poses
            ]
        table.header.frame_id = target_frame
        return table

    def _table_collision(self) -> CollisionObject:
        return self._table_collision_in_frame(self.planning_frame)

    def _position_in_frame(
        self,
        position: Sequence[float],
        target_frame: str,
        source_frame: str,
    ) -> tuple[float, float, float]:
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = (
            float(value) for value in position
        )
        pose.orientation.w = 1.0
        transform = self._lookup_transform_between(target_frame, source_frame)
        if transform is not None:
            pose = _transform_pose(pose, transform)
        return (
            float(pose.position.x),
            float(pose.position.y),
            float(pose.position.z),
        )

    def _base_pose_in_frame(self, target_frame: str):
        if target_frame == self.planning_frame:
            raise PlanningFailure(
                "base_reposition_frame must be a fixed world frame, not "
                f"the planning frame {self.planning_frame!r}"
            )
        transform = self._lookup_transform_between(
            target_frame, self.planning_frame
        )
        quaternion = (
            transform.rotation.x,
            transform.rotation.y,
            transform.rotation.z,
            transform.rotation.w,
        )
        return (
            float(transform.translation.x),
            float(transform.translation.y),
            float(transform.translation.z),
            _yaw_from_quaternion(quaternion),
        )

    def _validate_base_approach_reach(
        self,
        approach: BaseApproachPose,
        detected_target: DetectedTarget,
        resolved,
        geometry,
        expanded: JointSolution,
    ) -> None:
        """Reject a base goal that is safe for Nav2 but useless to the arm."""

        candidate_target = (
            approach.object_distance,
            0.0,
            float(detected_target.grasp_position[2]),
        )
        saved_pitch = self._tool_pitch_used
        saved_target = self._grasp_target_used
        try:
            if grasp_mode(resolved) == "top":
                self._top_motion_options(
                    candidate_target, resolved, geometry, expanded.values
                )
            else:
                self._build_side_motion(
                    candidate_target, resolved, expanded.values
                )
        except PlanningFailure as error:
            raise ReachabilityFailure(
                "the closest safe base pose on the current table side cannot "
                f"reach {resolved.canonical_name}: base-to-object distance "
                f"{approach.object_distance:.3f} m with table clearance "
                f"{approach.table_clearance:.3f} m ({error})"
            ) from error
        finally:
            self._tool_pitch_used = saved_pitch
            self._grasp_target_used = saved_target

    def _ensure_folded_for_base_reposition(
        self, current: JointSolution, folded: JointSolution
    ) -> None:
        if self._joint_pose_reached(current, folded):
            self._fold_completed = True
            return
        self.get_logger().info(
            "底盘二次定位前机械臂不在 folded 状态；先在桌面碰撞约束下折叠。"
        )
        self._add_table()
        plan = self._plan("fold_before_base_reposition", folded, current)
        self._arm_motion_started = True
        self._execute_plans([plan])
        self._fold_completed = True
        self._remove_table()

    def _navigate_to_base_approach(
        self, approach: BaseApproachPose, frame_id: str
    ) -> None:
        server_timeout = float(self.get_parameter("server_timeout").value)
        if not self.navigate_client.wait_for_server(timeout_sec=server_timeout):
            raise PlanningFailure("Nav2 /navigate_to_pose is unavailable")
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = approach.x
        goal.pose.pose.position.y = approach.y
        goal.pose.pose.orientation.z = math.sin(approach.yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(approach.yaw / 2.0)
        self._execute_navigation_goal(goal, "base reposition", "base_reposition_timeout")

    def _execute_navigation_goal(
        self, goal: NavigateToPose.Goal, context: str, timeout_parameter: str
    ) -> None:
        """Send one NavigateToPose goal and require a successful result."""

        timeout = float(self.get_parameter(timeout_parameter).value)
        if timeout <= 0.0:
            raise PlanningFailure(f"{timeout_parameter} must be positive")
        try:
            handle = self._wait_future(
                self.navigate_client.send_goal_async(goal),
                timeout,
                f"send {context} goal",
            )
            if not handle.accepted:
                raise PlanningFailure(f"Nav2 rejected the {context} goal")
            result_future = handle.get_result_async()
            try:
                wrapped = self._wait_future(
                    result_future, timeout, f"execute {context}"
                )
            except PlanningFailure:
                try:
                    self._wait_future(
                        handle.cancel_goal_async(),
                        min(2.0, timeout),
                        f"cancel timed-out {context}",
                    )
                except PlanningFailure as cancel_error:
                    self.get_logger().warning(
                        f"Nav2 goal cancellation was not confirmed: {cancel_error}"
                    )
                raise
        except PlanningFailure as error:
            raise ExecutionFailure(str(error)) from error
        if wrapped.status != GoalStatus.STATUS_SUCCEEDED:
            raise ExecutionFailure(
                f"Nav2 {context} failed with action status {wrapped.status}"
            )

    def recover_to_waypoint(
        self,
        frame_id: str,
        position: Sequence[float],
        orientation: Sequence[float],
        name: str = "",
    ) -> None:
        """Manual recovery: fold the arm, then drive back to a recorded waypoint.

        The arm must be folded before the base moves, and the base returns to
        the last grasp waypoint so the next command starts from a known pose.
        A scene object still attached to the end effector aborts the recovery
        instead of folding a held payload into the robot.
        """

        if not self.execute_enabled:
            raise PlanningFailure(
                "manual recovery needs execute:=true so the arm can fold"
            )
        self._wait_for_interfaces()
        self._wait_for_stopped_base()
        self._wait_for_current_joints()
        self._wait_for_gripper_joint()
        self._fold_arm_for_recovery()
        label = name or "recovery waypoint"
        self.get_logger().info(
            f"机械臂已 folded，底盘开始返回 {label}：frame={frame_id}, "
            f"x={float(position[0]):.3f}, y={float(position[1]):.3f}。"
        )
        goal = waypoint_goal(frame_id, position, orientation)
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        self._execute_navigation_goal(
            goal, f"recovery to {label}", "recovery_navigate_timeout"
        )
        self._wait_for_stopped_base()
        self.get_logger().info(
            f"底盘已回到 {label} 并停稳；恢复流程结束。"
        )

    def _fold_arm_for_recovery(self) -> None:
        """Restore the folded carry pose without folding a held object."""

        if self._attached_scene_objects():
            raise ExecutionFailure(
                "恢复中止：MoveIt 场景显示末端仍附着物体；"
                "请先手动释放物体或清空场景后再执行恢复命令。"
            )
        folded = self._configured_joint_pose("folded_joint_positions")
        current = JointSolution(*self._wait_for_current_joints())
        if self._joint_pose_reached(current, folded):
            self.get_logger().info("机械臂已经处于 folded 状态，无需折叠。")
            self._fold_completed = True
            return
        self.get_logger().info("恢复命令：先把机械臂折叠到 folded 位姿。")
        self._table = self._table_collision()
        self._add_table()
        try:
            plan = self._plan("fold_recovery", folded, current)
            self._arm_motion_started = True
            self._execute_plans([plan])
        finally:
            self._remove_table()
        self._fold_completed = True

    def _attached_scene_objects(self) -> bool:
        """True when the MoveIt scene still attaches an object to the robot."""

        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.ROBOT_STATE
        response = self._wait_future(
            self.get_scene_client.call_async(request),
            float(self.get_parameter("stage_timeout").value),
            "read attached objects for recovery",
        )
        return bool(response.scene.robot_state.attached_collision_objects)

    def _base_reposition_allowed(self) -> bool:
        """True when the docking pose may actually drive the base."""

        return self.execute_enabled and bool(
            self.get_parameter("base_reposition_enabled").value
        )

    def _object_aligned_approach(
        self,
        detected_target: DetectedTarget,
        resolved,
        geometry,
        expanded: JointSolution,
        clearance_override: float | None = None,
    ) -> tuple[str, BaseApproachPose, float]:
        """Compute the object-aligned docking pose without driving anywhere.

        Returns the frame, the safe docking pose and how far the base must yaw
        to face the object, so callers can decide whether aligning is worth a
        base move before committing to one.
        """

        frame_id = str(
            self.get_parameter("base_reposition_frame").value
        ).lstrip("/")
        if not frame_id:
            raise PlanningFailure("base_reposition_frame must not be empty")
        clearance = float(
            self.get_parameter("base_reposition_table_clearance").value
        )
        if clearance_override is not None:
            # A reach recovery docks closer to the table than the preferred
            # pose, still bounded by base_reposition_min_table_clearance below.
            clearance = float(clearance_override)
            self.get_logger().info(
                f"抓取恢复：本次靠近使用桌沿净距 {clearance:.3f} m"
                f"（首选 {float(self.get_parameter('base_reposition_table_clearance').value):.3f} m）。"
            )
        minimum_clearance = float(
            self.get_parameter("base_reposition_min_table_clearance").value
        )
        retry_step = float(
            self.get_parameter("base_reposition_retry_step").value
        )
        maximum_retries = int(
            self.get_parameter("grasp_max_recovery_attempts").value
        )
        maximum_translation = float(
            self.get_parameter("base_reposition_max_translation").value
        )
        if maximum_translation <= 0.0:
            raise PlanningFailure(
                "base_reposition_max_translation must be positive"
            )
        try:
            clearance_options = base_clearance_candidates(
                clearance, minimum_clearance, retry_step, maximum_retries
            )
        except ValueError as error:
            raise PlanningFailure(str(error)) from error

        table = self._table_collision_in_frame(frame_id)
        if len(table.primitives) != 1 or len(table.primitive_poses) != 1:
            raise PlanningFailure("dining table must have one primitive pose")
        shape = table.primitives[0]
        pose = table.primitive_poses[0]
        if shape.type != SolidPrimitive.BOX or len(shape.dimensions) < 2:
            raise PlanningFailure("dining table reposition geometry is not a box")
        table_yaw = _yaw_from_quaternion(_pose_tuple(pose)[1])
        object_position = self._position_in_frame(
            detected_target.object_center, frame_id, self.planning_frame
        )
        base_x, base_y, unused_base_z, base_yaw = self._base_pose_in_frame(
            frame_id
        )
        approach = None
        reach_failure = None
        for index, candidate_clearance in enumerate(clearance_options):
            try:
                candidate = table_approach_pose(
                    (pose.position.x, pose.position.y),
                    table_yaw,
                    shape.dimensions,
                    object_position,
                    (base_x, base_y, base_yaw),
                    candidate_clearance,
                )
            except ValueError as error:
                raise PlanningFailure(str(error)) from error
            if candidate.translation > maximum_translation:
                # The preferred clearance is the farthest pose from the table,
                # so it already minimises the drive; a closer retry only ever
                # asks for more travel.
                raise PlanningFailure(
                    "safe object-aligned base pose requires "
                    f"{candidate.translation:.3f} m travel, above the configured "
                    f"{maximum_translation:.3f} m local-reposition limit"
                )
            try:
                self._validate_base_approach_reach(
                    candidate, detected_target, resolved, geometry, expanded
                )
            except ReachabilityFailure as error:
                reach_failure = error
                if index + 1 < len(clearance_options):
                    self.get_logger().warning(
                        f"抓取可达性优化：桌沿净距 {candidate_clearance:.3f} m 的"
                        f"候选底盘位姿不可用（{error}）；第 {index + 1}/"
                        f"{len(clearance_options) - 1} 次优化将净距降到 "
                        f"{clearance_options[index + 1]:.3f} m 再试。"
                    )
                continue
            approach = candidate
            break
        if approach is None:
            raise reach_failure or ReachabilityFailure(
                "no safe base approach is inside the arm workspace"
            )

        yaw_change = abs(_wrapped_angle(approach.yaw - base_yaw))
        self.get_logger().info(
            "目标物体对应的安全底盘位姿：frame=%s, x=%.3f, y=%.3f, "
            "yaw=%.1f°, 当前桌边=%s, 桌沿净距=%.3f m, 物体距离=%.3f m，"
            "偏轴=%.1f°。"
            % (
                frame_id,
                approach.x,
                approach.y,
                math.degrees(approach.yaw),
                approach.table_side,
                approach.table_clearance,
                approach.object_distance,
                math.degrees(yaw_change),
            )
        )
        return frame_id, approach, yaw_change

    def _alignment_needed(
        self,
        detected_target: DetectedTarget,
        resolved,
        geometry,
        expanded: JointSolution,
    ) -> bool:
        """Decide whether to dock before the first grasp plan.

        The catalogue's front-surface depth correction assumes the object faces
        the robot, and an oblique approach also sweeps the wrist closer to the
        table edge.  A small off-axis view is harmless and must not cost a base
        move; only a deviation beyond ``base_reposition_align_yaw_threshold``
        earns the aligning secondary positioning.
        """

        if not self._base_reposition_allowed():
            return False
        threshold = float(
            self.get_parameter("base_reposition_align_yaw_threshold").value
        )
        if threshold <= 0.0:
            raise PlanningFailure(
                "base_reposition_align_yaw_threshold must be positive"
            )
        try:
            unused_frame, unused_approach, yaw_change = (
                self._object_aligned_approach(
                    detected_target, resolved, geometry, expanded
                )
            )
        except PlanningFailure as error:
            # An unreachable docking pose is no reason to refuse an in-place
            # grasp; plan where the robot stands and let a failure decide.
            self.get_logger().warning(
                f"无法评估底盘对齐位姿（{error}）；先在原地尝试抓取规划。"
            )
            return False
        if yaw_change <= threshold:
            self.get_logger().info(
                f"目标偏轴 {math.degrees(yaw_change):.1f}°，未超过对齐阈值 "
                f"{math.degrees(threshold):.1f}°；先在原地尝试抓取规划。"
            )
            return False
        self.get_logger().warning(
            f"目标偏轴 {math.degrees(yaw_change):.1f}°，超过对齐阈值 "
            f"{math.degrees(threshold):.1f}°；先做底盘二次定位对齐，再规划抓取。"
        )
        return True

    def _maybe_reposition_base(
        self,
        detected_target: DetectedTarget,
        catalog,
        resolved,
        geometry,
        expanded: JointSolution,
        folded: JointSolution,
        clearance_override: float | None = None,
    ) -> DetectedTarget:
        if not self._base_reposition_allowed():
            return detected_target

        translation_tolerance = float(
            self.get_parameter("base_reposition_translation_tolerance").value
        )
        yaw_tolerance = float(
            self.get_parameter("base_reposition_yaw_tolerance").value
        )
        if translation_tolerance < 0.0 or yaw_tolerance < 0.0:
            raise PlanningFailure("invalid base reposition safety parameters")
        frame_id, approach, yaw_change = self._object_aligned_approach(
            detected_target, resolved, geometry, expanded, clearance_override
        )
        if (
            approach.translation <= translation_tolerance
            and yaw_change <= yaw_tolerance
        ):
            self.get_logger().info(
                "底盘已位于目标物体的安全抓取位姿容差内，无需二次导航。"
            )
            return detected_target

        current = JointSolution(*self._wait_for_current_joints())
        self._ensure_folded_for_base_reposition(current, folded)
        # The table belongs to MoveIt's stationary-arm scene only.  Nav2 owns
        # obstacle avoidance while the base moves, so never retain a table
        # transformed with the old map->base_link relation during navigation.
        self._remove_table()
        self.get_logger().info(
            "机械臂保持 folded，开始目标物体驱动的底盘二次定位："
            f"平移 {approach.translation:.3f} m，转向 "
            f"{math.degrees(yaw_change):.1f}°。"
        )
        self._navigate_to_base_approach(approach, frame_id)
        self._wait_for_stopped_base()

        # Discard samples collected while the camera was moving.  Rebuild the
        # table in the new base frame, then require a fresh stable YOLO target.
        with self._detection_condition:
            self._detection_messages.clear()
        self._table = self._table_collision()
        refreshed = self._wait_for_named_target(catalog, resolved, geometry)
        self.get_logger().info(
            "底盘二次定位完成；已在新位姿重新获取稳定 YOLO 坐标，"
            "接下来重新进行 expanded 与完整抓取预规划。"
        )
        return refreshed

    def _table_geometry(self):
        table = self._table
        if table is None or len(table.primitives) != 1:
            raise PlanningFailure("dining table collision is unavailable")
        table_shape = table.primitives[0]
        table_pose = table.primitive_poses[0]
        if table_shape.type != SolidPrimitive.BOX:
            raise PlanningFailure("dining table surface is not a box")
        table_top = table_pose.position.z + table_shape.dimensions[2] / 2.0
        return table_shape, table_pose, table_top

    def _validate_tabletop_footprint(self, center, geometry) -> None:
        table_shape, table_pose, unused = self._table_geometry()
        delta = (
            center[0] - table_pose.position.x,
            center[1] - table_pose.position.y,
            center[2] - table_pose.position.z,
        )
        table_q = _pose_tuple(table_pose)[1]
        local = _rotate(delta, (-table_q[0], -table_q[1], -table_q[2], table_q[3]))

        arm = self._arm_geometry()
        dx, dy = center[0] - arm.mount_x, center[1] - arm.mount_y
        radial = math.hypot(dx, dy)
        if radial <= 1e-6:
            raise PlanningFailure("detected object lies on the arm base axis")
        approach_axis = (dx / radial, dy / radial, 0.0)
        cross_axis = (-approach_axis[1], approach_axis[0], 0.0)
        local_approach = _rotate(
            approach_axis,
            (-table_q[0], -table_q[1], -table_q[2], table_q[3]),
        )
        local_cross = _rotate(
            cross_axis,
            (-table_q[0], -table_q[1], -table_q[2], table_q[3]),
        )
        footprint_x = (
            abs(local_approach[0]) * geometry.approach_depth
            + abs(local_cross[0]) * geometry.grasp_width
        ) / 2.0
        footprint_y = (
            abs(local_approach[1]) * geometry.approach_depth
            + abs(local_cross[1]) * geometry.grasp_width
        ) / 2.0
        xy_tolerance = float(self.get_parameter("table_xy_tolerance").value)
        if (
            abs(local[0]) + footprint_x
            > table_shape.dimensions[0] / 2.0 + xy_tolerance
            or abs(local[1]) + footprint_y
            > table_shape.dimensions[1] / 2.0 + xy_tolerance
        ):
            raise PlanningFailure(
                "detected object footprint is outside the dining tabletop"
            )

    def _detection_to_target(self, message, detected, geometry) -> DetectedTarget:
        source_frame = message.header.frame_id.lstrip("/")
        if not source_frame:
            raise PlanningFailure("detection message has an empty frame_id")
        surface_pose = Pose()
        surface_pose.position = detected.pose.position
        surface_pose.orientation.w = 1.0
        transform = self._lookup_transform(
            source_frame, message.header.stamp, timeout=0.5
        )
        if transform is not None:
            surface_pose = _transform_pose(surface_pose, transform)
        surface = (
            float(surface_pose.position.x),
            float(surface_pose.position.y),
            float(surface_pose.position.z),
        )
        if not all(math.isfinite(value) for value in surface):
            raise PlanningFailure("YOLO detection contains non-finite coordinates")

        unused_shape, unused_pose, table_top = self._table_geometry()
        height_tolerance = float(
            self.get_parameter("detection_surface_height_tolerance").value
        )
        if not (
            table_top - height_tolerance
            <= surface[2]
            <= table_top + geometry.height + height_tolerance
        ):
            raise PlanningFailure(
                f"detected surface z={surface[2]:.3f} m is inconsistent with "
                f"table z={table_top:.3f} m and object height={geometry.height:.3f} m"
            )

        center_z = table_top + geometry.height / 2.0
        pose_reference = str(
            self.get_parameter("detection_pose_reference").value
        ).strip()
        if pose_reference == "front_surface":
            arm = self._arm_geometry()
            try:
                center = object_center_from_front_surface(
                    surface,
                    (arm.mount_x, arm.mount_y),
                    geometry.approach_depth,
                    center_z,
                )
            except GraspKinematicsError as error:
                raise PlanningFailure(str(error)) from error
        elif pose_reference == "center_xy":
            center = (surface[0], surface[1], center_z)
        else:
            raise PlanningFailure(
                "detection_pose_reference must be front_surface or center_xy"
            )
        self._validate_tabletop_footprint(center, geometry)

        minimum_grasp_height = float(
            self.get_parameter("minimum_grasp_height_above_table").value
        )
        grasp = (
            center[0],
            center[1],
            max(center[2], table_top + minimum_grasp_height),
        )
        return DetectedTarget(
            detected.tracking_id,
            float(detected.confidence),
            surface,
            center,
            grasp,
        )

    def _wait_for_named_target(self, catalog, resolved, geometry) -> DetectedTarget:
        timeout = float(self.get_parameter("detection_timeout").value)
        minimum_confidence = float(
            self.get_parameter("minimum_detection_confidence").value
        )
        required_samples = int(
            self.get_parameter("minimum_detection_samples").value
        )
        consistency = float(
            self.get_parameter("detection_consistency_tolerance").value
        )
        if timeout <= 0.0 or required_samples <= 0 or consistency < 0.0:
            raise PlanningFailure("invalid detection wait parameters")

        deadline = time.monotonic() + timeout
        samples: list[DetectedTarget] = []
        last_rejection = "no matching YOLO detection was received"
        while time.monotonic() < deadline:
            with self._detection_condition:
                if not self._detection_messages:
                    self._detection_condition.wait(
                        timeout=min(0.2, max(0.0, deadline - time.monotonic()))
                    )
                messages = self._detection_messages[:]
                self._detection_messages.clear()
            for message in messages:
                matches = []
                for detected in message.objects:
                    try:
                        canonical = catalog.canonical_name(detected.class_name)
                    except ObjectCatalogError:
                        continue
                    if canonical != resolved.canonical_name:
                        continue
                    if float(detected.confidence) < minimum_confidence:
                        last_rejection = (
                            f"{canonical} confidence {detected.confidence:.3f} is below "
                            f"{minimum_confidence:.3f}"
                        )
                        continue
                    matches.append(detected)
                if not matches:
                    continue
                detected = max(matches, key=lambda item: item.confidence)
                if len(matches) > 1:
                    self.get_logger().warning(
                        f"Received {len(matches)} {resolved.canonical_name} detections; "
                        "using the highest-confidence candidate."
                    )
                try:
                    candidate = self._detection_to_target(
                        message, detected, geometry
                    )
                except PlanningFailure as error:
                    last_rejection = str(error)
                    samples.clear()
                    continue

                if samples:
                    reference = samples[-1].object_center
                    if math.dist(candidate.object_center, reference) > consistency:
                        last_rejection = (
                            "matching detections are not spatially stable within "
                            f"{consistency:.3f} m"
                        )
                        samples = [candidate]
                        continue
                samples.append(candidate)
                if len(samples) < required_samples:
                    continue

                selected = samples[-required_samples:]
                aggregate_surface = tuple(
                    statistics.median(
                        sample.surface_position[index] for sample in selected
                    )
                    for index in range(3)
                )
                aggregate_center = tuple(
                    statistics.median(
                        sample.object_center[index] for sample in selected
                    )
                    for index in range(3)
                )
                aggregate_grasp = tuple(
                    statistics.median(
                        sample.grasp_position[index] for sample in selected
                    )
                    for index in range(3)
                )
                return DetectedTarget(
                    selected[-1].tracking_id,
                    statistics.median(sample.confidence for sample in selected),
                    aggregate_surface,
                    aggregate_center,
                    aggregate_grasp,
                )

        topic = str(self.get_parameter("detections_topic").value)
        raise PlanningFailure(
            f"no valid {resolved.canonical_name!r} detection in the grasp region "
            f"on {topic} within {timeout:.1f} s; last rejection: {last_rejection}"
        )

    def _arm_geometry(self) -> ArmGeometry:
        return ArmGeometry(
            mount_x=float(self.get_parameter("arm_mount_x").value),
            mount_y=float(self.get_parameter("arm_mount_y").value),
            shoulder_z=float(self.get_parameter("arm_shoulder_z").value),
            upper_x=float(self.get_parameter("arm_upper_x").value),
            upper_z=float(self.get_parameter("arm_upper_z").value),
            forearm_length=float(
                self.get_parameter("arm_forearm_length").value
            ),
            tool_length=float(self.get_parameter("arm_tool_length").value),
            joint_limit_margin=float(
                self.get_parameter("joint_limit_margin").value
            ),
        )

    def _verify_arm_model(self, current: JointSolution) -> None:
        """Refuse to grasp when the analytic arm no longer matches the URDF.

        The whole grasp pose is derived analytically from the link lengths in
        ``arm_upper_x`` / ``arm_upper_z`` / ``arm_forearm_length`` /
        ``arm_tool_length`` / ``arm_shoulder_z``.  Whenever the description
        package changes (for example a longer link3/link4), those parameters
        must move with it, otherwise the plan silently aims at the wrong point.
        The check compares the analytic TCP with the published
        ``end_effector_link`` transform while the arm is known to be still.
        """

        tolerance = float(self.get_parameter("arm_model_tolerance").value)
        if tolerance <= 0.0:
            raise PlanningFailure("arm_model_tolerance must be positive")
        try:
            transform = self._lookup_transform(
                self.end_effector_link, timeout=0.5
            )
        except PlanningFailure as error:
            self.get_logger().warning(
                f"Cannot verify the analytic arm model against TF: {error}"
            )
            return
        measured = (
            float(transform.translation.x),
            float(transform.translation.y),
            float(transform.translation.z),
        )
        expected = self._arm_geometry().forward(current)
        distance = math.dist(measured, expected)
        if distance > tolerance:
            raise PlanningFailure(
                f"analytic arm model is {distance:.3f} m away from the URDF "
                f"end effector (TF {tuple(round(value, 4) for value in measured)}, "
                f"analytic {tuple(round(value, 4) for value in expected)}); "
                "update arm_shoulder_z/arm_upper_x/arm_upper_z/"
                "arm_forearm_length/arm_tool_length to match "
                "open_manipulator_x_description/urdf/body.xacro"
            )
        self.get_logger().info(
            f"机械臂模型校验通过：解析 TCP 与 TF 偏差 {distance * 1000.0:.1f} mm。"
        )

    def _configured_joint_pose(self, parameter_name: str) -> JointSolution:
        values = tuple(
            float(value) for value in self.get_parameter(parameter_name).value
        )
        if len(values) != len(self.JOINT_NAMES):
            raise PlanningFailure(
                f"{parameter_name} must contain exactly {len(self.JOINT_NAMES)} values"
            )
        if not all(math.isfinite(value) for value in values):
            raise PlanningFailure(f"{parameter_name} contains a non-finite value")
        for name, value, limits in zip(
            self.JOINT_NAMES, values, self._arm_geometry().joint_limits
        ):
            if not limits[0] <= value <= limits[1]:
                raise PlanningFailure(
                    f"{parameter_name}: {name}={value:.6f} is outside "
                    f"[{limits[0]:.6f}, {limits[1]:.6f}]"
                )
        return JointSolution(*values)

    def _joint_pose_reached(
        self, current: JointSolution, target: JointSolution
    ) -> bool:
        tolerance = float(self.get_parameter("joint_goal_tolerance").value)
        return all(
            abs(actual - expected) <= tolerance
            for actual, expected in zip(current.values, target.values)
        )

    def _approach_distance(self, resolved) -> float:
        distance = float(resolved.grasp.get("approach_distance", 0.0))
        configured_distance = float(self.get_parameter("approach_distance").value)
        if configured_distance > 0.0:
            distance = configured_distance
        if distance <= 0.0:
            raise PlanningFailure("approach distance must be positive")
        return distance

    def _build_motion(self, target, current, resolved, geometry):
        """Plan the pre-grasp, approach and carry joints for the profile mode.

        Only the grasp pose changes between profiles: ``side`` keeps the
        validated horizontal approach, while ``top`` approaches from the
        robot's upper side along a 40..60 deg tool axis.  The lift/carry/return
        logic itself is shared.
        """

        if grasp_mode(resolved) == "top":
            return self._build_top_motion(target, resolved, geometry, current)
        return self._build_side_motion(target, resolved, current)

    def _build_side_motion(self, target, resolved, seed):
        self._tool_pitch_used = None
        self._grasp_target_used = tuple(float(value) for value in target)
        arm = self._arm_geometry()
        dx, dy = target[0] - arm.mount_x, target[1] - arm.mount_y
        radial = math.hypot(dx, dy)
        distance = self._approach_distance(resolved)
        if radial <= distance:
            raise PlanningFailure("invalid horizontal approach distance")
        pregrasp = (
            target[0] - distance * dx / radial,
            target[1] - distance * dy / radial,
            target[2],
        )
        step = float(self.get_parameter("cartesian_step").value)

        try:
            pregrasp_solution = arm.solve_horizontal(pregrasp, seed)
            approach_solutions = [pregrasp_solution]
            seed = pregrasp_solution.values
            for point in linear_positions(pregrasp, target, step):
                solution = arm.solve_horizontal(point, seed)
                approach_solutions.append(solution)
                seed = solution.values
            grasp_solution = approach_solutions[-1]
            lift_z, unused = arm.highest_horizontal_pose(
                target,
                ceiling_z=float(self.get_parameter("lift_ceiling_z").value),
                sample_step=float(self.get_parameter("lift_sample_step").value),
                limit_margin_z=float(
                    self.get_parameter("lift_limit_margin_z").value
                ),
                seed=grasp_solution.values,
            )
            lift_solutions = []
            seed = grasp_solution.values
            for point in linear_positions(
                target, (target[0], target[1], lift_z), step
            ):
                solution = arm.solve_horizontal(point, seed)
                lift_solutions.append(solution)
                seed = solution.values
        except GraspKinematicsError as error:
            raise reach_or_planning_failure(error) from error
        return self._finish_motion(
            approach_solutions, lift_solutions, grasp_solution, target, lift_z
        )

    def _build_top_motion(self, target, resolved, geometry, seed):
        """Plan a top grasp that approaches from the robot's upper side.

        The tool axis is tilted ``top_grasp_min_tool_pitch`` ..
        ``top_grasp_max_tool_pitch`` (40..60 deg) above the horizontal and the
        gripper travels along that axis onto the object, so the open jaws
        straddle the object exactly like the validated side grasp does.  A
        steeper angle puts the jaws more directly above the object but needs
        more joint4 travel and wrist reach, so the planner tries the steepest
        angle first and steps down until the whole approach and lift plan
        succeeds.  Tall objects therefore settle at a shallower angle than flat
        ones.  The band deliberately excludes a vertical approach: it keeps the
        jaws clear of the object top and works across the whole tabletop,
        whereas a vertical tool only reaches the tabletop close to the robot.
        """

        option = self._top_motion_options(target, resolved, geometry, seed)[0]
        self._select_top_motion(option, geometry)
        return option.approach, option.carry, option.lift_z

    def _top_motion_options(self, target, resolved, geometry, seed):
        """Return every analytically valid pitch, steepest first."""

        arm = self._arm_geometry()
        dx, dy = target[0] - arm.mount_x, target[1] - arm.mount_y
        radial = math.hypot(dx, dy)
        if radial <= 1e-6:
            raise PlanningFailure("detected object lies on the arm base axis")
        unit = (dx / radial, dy / radial)
        configured_distance = self._approach_distance(resolved)
        clearance = float(self.get_parameter("top_approach_clearance").value)
        unused_shape, unused_pose, table_top = self._table_geometry()
        object_top = (
            table_top + geometry.center_offset_z + geometry.height / 2.0
        )
        step = float(self.get_parameter("cartesian_step").value)

        options: list[TopMotionOption] = []
        failure: Exception | None = None
        for tool_pitch in self._top_tool_pitch_candidates():
            grasp_target = self._top_grasp_target(target, tool_pitch)
            # Backwards along the tool axis, i.e. inward and upward.
            direction = (
                math.cos(tool_pitch) * unit[0],
                math.cos(tool_pitch) * unit[1],
                -math.sin(tool_pitch),
            )
            distance = configured_distance
            rise = grasp_target[2] - (object_top + clearance)
            if rise < 0.0:
                distance = max(distance, -rise / math.sin(tool_pitch))
            pregrasp = (
                grasp_target[0] - distance * direction[0],
                grasp_target[1] - distance * direction[1],
                grasp_target[2] - distance * direction[2],
            )
            try:
                motion = self._plan_pitched_motion(
                    pregrasp, grasp_target, tool_pitch, seed, step
                )
            except (GraspKinematicsError, PlanningFailure) as error:
                failure = error
                continue
            options.append(
                TopMotionOption(
                    tool_pitch,
                    grasp_target,
                    tuple(motion[0]),
                    tuple(motion[1]),
                    motion[2],
                )
            )
        if options:
            return options
        detail = f"no top grasp pose inside the arm workspace: {failure}"
        if isinstance(failure, (ArmReachError, ReachabilityFailure)):
            # Every tried pitch was blocked by the workspace itself, so a
            # nearer base pose is worth another attempt.
            raise ReachabilityFailure(detail)
        raise PlanningFailure(detail)

    def _select_top_motion(self, option: TopMotionOption, geometry) -> None:
        self._tool_pitch_used = option.tool_pitch
        self._grasp_target_used = option.grasp_target
        self.get_logger().info(
            "Top grasp lock: tool pitch=%.1f deg above horizontal, "
            "TCP z=%.3f m (%s, object height %.3f m)."
            % (
                math.degrees(option.tool_pitch),
                option.grasp_target[2],
                "steepest reachable"
                if math.isclose(
                    option.tool_pitch,
                    float(
                        self.get_parameter("top_grasp_max_tool_pitch").value
                    ),
                )
                else "relaxed for reach/planning",
                geometry.height,
            )
        )

    def _top_grasp_target(self, target, tool_pitch):
        """Raise the TCP until the tilted open gripper clears the tabletop."""

        overhang = float(
            self.get_parameter("top_gripper_forward_overhang").value
        )
        half_height = float(
            self.get_parameter("top_gripper_half_height").value
        )
        clearance = float(self.get_parameter("top_table_clearance").value)
        if overhang < 0.0 or half_height < 0.0 or clearance < 0.0:
            raise PlanningFailure(
                "top gripper envelope and table clearance must be non-negative"
            )
        unused_shape, unused_pose, table_top = self._table_geometry()
        below_tcp = (
            overhang * math.sin(tool_pitch)
            + half_height * math.cos(tool_pitch)
        )
        return (
            float(target[0]),
            float(target[1]),
            max(float(target[2]), table_top + below_tcp + clearance),
        )

    def _top_tool_pitch_candidates(self) -> list[float]:
        minimum = float(self.get_parameter("top_grasp_min_tool_pitch").value)
        maximum = float(self.get_parameter("top_grasp_max_tool_pitch").value)
        for name, value in (
            ("top_grasp_min_tool_pitch", minimum),
            ("top_grasp_max_tool_pitch", maximum),
        ):
            if not 0.0 < value < math.pi / 2.0:
                raise PlanningFailure(f"{name} must be within (0, pi/2)")
        if minimum > maximum + 1e-9:
            raise PlanningFailure(
                "top_grasp_min_tool_pitch must not exceed "
                "top_grasp_max_tool_pitch"
            )
        step = math.radians(1.0)
        candidates = []
        pitch = maximum
        while pitch > minimum + 1e-9:
            candidates.append(pitch)
            pitch -= step
        candidates.append(minimum)
        return candidates

    def _plan_pitched_motion(self, pregrasp, target, tool_pitch, seed, step):
        arm = self._arm_geometry()
        pregrasp_solution = arm.solve_tool_pitch(
            pregrasp, tool_pitch, seed, context="top"
        )
        approach_solutions = [pregrasp_solution]
        seed = pregrasp_solution.values
        for point in linear_positions(pregrasp, target, step):
            solution = arm.solve_tool_pitch(
                point, tool_pitch, seed, context="top"
            )
            approach_solutions.append(solution)
            seed = solution.values
        grasp_solution = approach_solutions[-1]
        lift_z, unused = arm.highest_tool_pitch_pose(
            target,
            tool_pitch,
            ceiling_z=float(self.get_parameter("lift_ceiling_z").value),
            sample_step=float(self.get_parameter("lift_sample_step").value),
            limit_margin_z=float(self.get_parameter("lift_limit_margin_z").value),
            seed=grasp_solution.values,
            context="top",
        )
        lift_solutions = []
        seed = grasp_solution.values
        for point in linear_positions(
            target, (target[0], target[1], lift_z), step
        ):
            solution = arm.solve_tool_pitch(
                point, tool_pitch, seed, context="top"
            )
            lift_solutions.append(solution)
            seed = solution.values
        return self._finish_motion(
            approach_solutions, lift_solutions, grasp_solution, target, lift_z
        )

    def _finish_motion(
        self, approach_solutions, lift_solutions, grasp_solution, target, lift_z
    ):
        minimum_lift = float(self.get_parameter("minimum_lift_distance").value)
        available_lift = lift_z - target[2]
        minimum_safe_lift = float(
            self.get_parameter("minimum_safe_lift_distance").value
        )
        adaptive_enabled = bool(
            self.get_parameter("adaptive_grasp_recovery_enabled").value
        )
        try:
            effective_minimum = effective_lift_requirement(
                minimum_lift,
                available_lift,
                minimum_safe_lift,
                adaptive_enabled,
            )
        except ValueError as error:
            raise PlanningFailure(str(error)) from error
        if effective_minimum + 1e-6 < minimum_lift:
            self.get_logger().warning(
                "抬升高度优化：可用最大抬升 %.4f m 低于首选 %.3f m；"
                "本次将要求降到可用上限 %.4f m（硬安全下限 %.3f m）。"
                % (
                    available_lift,
                    minimum_lift,
                    effective_minimum,
                    minimum_safe_lift,
                )
            )
        return_solutions = list(reversed(lift_solutions[:-1])) + [grasp_solution]
        return approach_solutions, lift_solutions + return_solutions, lift_z

    def _robot_state(self, solution: JointSolution | None) -> RobotState:
        state = RobotState()
        state.is_diff = True
        if solution is not None:
            state.joint_state.name = list(self.JOINT_NAMES)
            state.joint_state.position = list(solution.values)
        return state

    def _plan(self, label: str, target: JointSolution, start: JointSolution | None):
        goal = MoveGroup.Goal()
        request = goal.request
        request.group_name = self.planning_group
        request.num_planning_attempts = int(
            self.get_parameter("planning_attempts").value
        )
        request.allowed_planning_time = float(
            self.get_parameter("planning_timeout").value
        )
        request.max_velocity_scaling_factor = float(
            self.get_parameter("velocity_scaling").value
        )
        request.max_acceleration_scaling_factor = float(
            self.get_parameter("acceleration_scaling").value
        )
        request.start_state = self._robot_state(start)
        tolerance = float(self.get_parameter("joint_goal_tolerance").value)
        constraints = Constraints()
        constraints.name = label
        for name, position in zip(self.JOINT_NAMES, target.values):
            constraint = JointConstraint()
            constraint.joint_name = name
            constraint.position = position
            constraint.tolerance_above = tolerance
            constraint.tolerance_below = tolerance
            constraint.weight = 1.0
            constraints.joint_constraints.append(constraint)
        request.goal_constraints = [constraints]
        goal.planning_options.plan_only = True
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True

        stage_timeout = float(self.get_parameter("stage_timeout").value)
        handle = self._wait_future(
            self.move_client.send_goal_async(goal), stage_timeout, f"send {label} plan"
        )
        if not handle.accepted:
            raise PlanningFailure(f"MoveIt rejected the {label} planning request")
        wrapped = self._wait_future(
            handle.get_result_async(), stage_timeout, f"wait for {label} plan"
        )
        code = wrapped.result.error_code.val
        if code != 1:
            name = self.error_names.get(code, "UNKNOWN")
            raise PlanningFailure(f"{label}: MoveIt {name} ({code})")
        trajectory = wrapped.result.planned_trajectory
        if not trajectory.joint_trajectory.points:
            raise PlanningFailure(f"{label}: MoveIt returned an empty trajectory")
        return PlannedSegment(label, trajectory)

    def _plan_chain(
        self,
        prefix: str,
        targets: Sequence[JointSolution],
        start: JointSolution | None = None,
    ) -> list[PlannedSegment]:
        plans = []
        previous = start
        for index, target in enumerate(targets, start=1):
            label = f"{prefix}_{index:02d}"
            plans.append(self._plan(label, target, previous))
            previous = target
        return plans

    def _preplan_top_options(
        self,
        options: Sequence[TopMotionOption],
        expanded: JointSolution,
        folded: JointSolution,
        geometry,
    ):
        """Try alternate pitches until MoveIt accepts the complete cycle."""

        failures = []
        for option in options:
            grasp_solution = option.approach[-1]
            try:
                approach_plans = self._plan_chain(
                    "approach", option.approach, expanded
                )
                # Preflight the complete lift-and-return cycle before any arm
                # motion.  A pitch is not selected merely because its IK works.
                self._plan_chain(
                    "carry_preflight", option.carry, grasp_solution
                )
                fold_plans = [self._plan("fold", folded, grasp_solution)]
            except PlanningFailure as error:
                failures.append(
                    f"{math.degrees(option.tool_pitch):.1f} deg: {error}"
                )
                self.get_logger().warning(
                    "Top grasp pitch %.1f deg failed MoveIt preflight; "
                    "trying the next candidate: %s"
                    % (math.degrees(option.tool_pitch), error)
                )
                continue
            self._select_top_motion(option, geometry)
            return option, approach_plans, fold_plans
        detail = "; ".join(failures[-3:])
        raise PlanningFailure(
            "MoveIt rejected every analytically valid top-grasp pitch"
            + (f"; last failures: {detail}" if detail else "")
        )

    def _execute_plans(self, plans: Sequence[PlannedSegment]) -> None:
        """Run MoveIt trajectories to completion.

        No grasp check runs here: lift and return must not be interrupted by
        contact or pressure observations.  The verified squeeze is maintained
        by the pressure hold instead, and is never released mid-air.
        """

        timeout_scale = float(
            self.get_parameter("execution_timeout_scale").value
        )
        if timeout_scale < 1.0:
            raise ExecutionFailure("execution_timeout_scale must be at least 1.0")
        stage_timeout = float(self.get_parameter("stage_timeout").value)
        for plan in plans:
            # Never cancel a slow-but-valid trajectory halfway; the planned
            # duration already accounts for the configured velocity scaling.
            timeout = execution_timeout(
                stage_timeout,
                planned_trajectory_seconds(plan.trajectory),
                timeout_scale,
            )
            goal = ExecuteTrajectory.Goal()
            goal.trajectory = plan.trajectory
            try:
                handle = self._wait_future(
                    self.execute_client.send_goal_async(goal),
                    timeout,
                    f"send {plan.label} trajectory",
                )
            except PlanningFailure as error:
                raise ExecutionFailure(str(error)) from error
            if not handle.accepted:
                raise ExecutionFailure(f"MoveIt rejected {plan.label} execution")
            result_future = handle.get_result_async()
            try:
                wrapped = self._wait_future(
                    result_future, timeout, f"execute {plan.label}"
                )
            except PlanningFailure as error:
                if not result_future.done():
                    handle.cancel_goal_async()
                raise ExecutionFailure(str(error)) from error
            except ExecutionFailure:
                if not result_future.done():
                    handle.cancel_goal_async()
                raise
            code = wrapped.result.error_code.val
            if wrapped.status != GoalStatus.STATUS_SUCCEEDED or code != 1:
                name = self.error_names.get(code, "UNKNOWN")
                raise ExecutionFailure(f"{plan.label}: MoveIt {name} ({code})")

    def return_to_folded_after_failure(self) -> None:
        """Best-effort recovery when execution moved the arm but holds no object."""

        if (
            not self.execute_enabled
            or not self._arm_motion_started
            or self._fold_completed
        ):
            return
        if self._target_attached:
            self.get_logger().error(
                "抓取物仍附着在末端，跳过自动折叠，避免携物折叠造成碰撞或掉落。"
            )
            return
        try:
            folded = self._configured_joint_pose("folded_joint_positions")
            current = JointSolution(*self._wait_for_current_joints())
            if not self._joint_pose_reached(current, folded):
                recovery = self._plan("fold_recovery", folded, None)
                self._execute_plans([recovery])
            self._fold_completed = True
            self.get_logger().info("异常恢复完成：机械臂已回到折叠状态。")
        except (PlanningFailure, ExecutionFailure) as error:
            self.get_logger().error(f"异常后无法自动回到折叠状态：{error}")

    def _start_gripper_command(self, position: float, closing: bool):
        goal = GripperCommand.Goal()
        goal.command.position = position
        goal.command.max_effort = float(
            self.get_parameter("gripper_max_effort").value
        )
        timeout = float(self.get_parameter("stage_timeout").value)
        operation = "close" if closing else "open"
        try:
            handle = self._wait_future(
                self.gripper_client.send_goal_async(goal),
                timeout,
                f"send gripper {operation}",
            )
        except PlanningFailure as error:
            raise ExecutionFailure(str(error)) from error
        if not handle.accepted:
            raise ExecutionFailure(f"gripper rejected {operation} command")
        return handle, handle.get_result_async()

    def _finish_gripper_command(self, result_future, closing: bool):
        timeout = float(self.get_parameter("stage_timeout").value)
        operation = "close" if closing else "open"
        try:
            wrapped = self._wait_future(
                result_future, timeout, f"wait for gripper {operation}"
            )
        except PlanningFailure as error:
            raise ExecutionFailure(str(error)) from error
        raw_result = wrapped.result
        result = GripperMotionResult(
            position=float(raw_result.position),
            effort=float(raw_result.effort),
            stalled=bool(raw_result.stalled),
            reached_goal=bool(raw_result.reached_goal),
        )
        successful = result.reached_goal or (closing and result.stalled)
        if wrapped.status != GoalStatus.STATUS_SUCCEEDED or not successful:
            raise ExecutionFailure(f"gripper failed to {operation}")
        return result

    def _command_gripper(self, position: float, closing: bool):
        if not closing:
            # Stop re-sending the squeeze before the release command, so the
            # hold can never race an intentional open.
            self._stop_gripper_pressure_hold()
        unused_handle, result_future = self._start_gripper_command(position, closing)
        result = self._finish_gripper_command(result_future, closing)
        if not closing:
            self._gripper_hold_position = None
        return result

    def _send_gripper_pressure_command(
        self, position: float, max_effort: float
    ) -> None:
        """Fire one squeeze command without waiting for its result."""

        goal = GripperCommand.Goal()
        goal.command.position = float(position)
        goal.command.max_effort = float(max_effort)
        future = self.gripper_client.send_goal_async(goal)
        future.add_done_callback(self._on_pressure_command_sent)

    def _on_pressure_command_sent(self, future) -> None:
        try:
            handle = future.result()
        except Exception as error:  # noqa: BLE001 - the hold keeps retrying
            self.get_logger().warning(
                f"夹持压力保持命令发送失败，将继续重发：{error}",
                throttle_duration_sec=2.0,
            )
            return
        if not handle.accepted:
            self.get_logger().warning(
                "夹持压力保持命令被夹爪控制器拒绝，将继续重发。",
                throttle_duration_sec=2.0,
            )

    def _on_gripper_pressure_hold_error(self, error: Exception) -> None:
        self.get_logger().warning(
            f"夹持压力保持命令异常，将继续重发：{error}",
            throttle_duration_sec=2.0,
        )

    def _start_gripper_pressure_hold(self) -> None:
        """Keep both fingers loaded from lift start until the cycle ends."""

        if self._gripper_pressure_hold is not None:
            return
        if not bool(
            self.get_parameter("gripper_pressure_hold_enabled").value
        ):
            self.get_logger().warning(
                "夹持压力保持已关闭：抬升期间只依赖最后一次闭合位置目标。"
            )
            return
        if self._gripper_hold_position is None:
            raise ExecutionFailure(
                "cannot hold grasp pressure without a verified pressure target"
            )
        try:
            hold = GripperPressureHold(
                self._gripper_hold_position,
                float(self.get_parameter("gripper_max_effort").value),
                float(self.get_parameter("gripper_pressure_hold_period").value),
                self._send_gripper_pressure_command,
                self._on_gripper_pressure_hold_error,
            )
        except ValueError as error:
            raise ExecutionFailure(str(error)) from error
        hold.start()
        self._gripper_pressure_hold = hold
        self.get_logger().info(
            f"夹持压力保持已启动：每 {hold.period:.2f} s 重发一次 "
            f"joint={hold.position:.5f}、effort={hold.max_effort:.2f} N·m，"
            "直到本次抓取结束。"
        )

    def _stop_gripper_pressure_hold(self) -> None:
        hold = self._gripper_pressure_hold
        self._gripper_pressure_hold = None
        if hold is None:
            return
        if hold.stop():
            self.get_logger().info(
                f"夹持压力保持结束：抬升/返回期间共重发 {hold.resends} 次压力命令。"
            )
        else:
            self.get_logger().warning(
                "夹持压力保持线程未在超时内退出；松开命令仍会发送。"
            )

    def _measured_gripper_pressure_state(self) -> tuple[float, float]:
        """Return fresh measured position and effort for pressure checks."""

        poll_period = float(
            self.get_parameter("gripper_contact_poll_period").value
        )
        maximum_age = max(poll_period * 4.0, 0.5)
        now = time.monotonic()
        position = self._joint_positions.get(self.GRIPPER_JOINT_NAME)
        if (
            position is None
            or now - self._gripper_joint_received_at > maximum_age
        ):
            raise ExecutionFailure(
                "cannot verify gripper pressure from stale joint position"
            )
        effort = self._gripper_joint_effort
        if (
            effort is None
            or now - self._gripper_joint_effort_received_at > maximum_age
        ):
            raise ExecutionFailure(
                "cannot verify gripper pressure without fresh measured effort"
            )
        return float(position), float(effort)

    def _collision_robot_state(self) -> RobotState:
        """Snapshot the measured arm and gripper joints for collision checks."""

        names = (*self.JOINT_NAMES, self.GRIPPER_JOINT_NAME)
        missing = [name for name in names if name not in self._joint_positions]
        if missing:
            raise ExecutionFailure(
                "cannot verify gripper contact; missing joint state: "
                + ", ".join(missing)
            )
        state = RobotState()
        state.is_diff = True
        state.joint_state.name = list(names)
        state.joint_state.position = [self._joint_positions[name] for name in names]
        return state

    def _target_finger_contacts(self, timeout: float | None = None) -> set[str]:
        if self._target is None or not self._target_world_added:
            raise ExecutionFailure(
                "cannot verify gripper contact before adding the target model"
            )
        request = GetStateValidity.Request()
        request.robot_state = self._collision_robot_state()
        # An empty group checks the complete robot, including the gripper group;
        # the manipulator planning group alone does not contain both fingers.
        request.group_name = ""
        wait_timeout = (
            float(self.get_parameter("stage_timeout").value)
            if timeout is None
            else timeout
        )
        try:
            response = self._wait_future(
                self.state_validity_client.call_async(request),
                wait_timeout,
                "check target/finger collision",
            )
        except PlanningFailure as error:
            raise ExecutionFailure(str(error)) from error
        return contacting_target_fingers(
            response.contacts, self._target.id, self.GRIPPER_CONTACT_LINKS
        )

    @staticmethod
    def _cancel_gripper_command(handle) -> None:
        """Best-effort cancellation when contact monitoring itself fails."""

        try:
            handle.cancel_goal_async()
        except Exception:  # pragma: no cover - middleware shutdown edge case
            pass

    def _close_gripper_and_verify_grasp(self, geometry) -> None:
        """Close to the model radius, then retain physical squeeze pressure."""

        closed_position = float(
            self.get_parameter("gripper_closed_position").value
        )
        poll_period = float(
            self.get_parameter("gripper_contact_poll_period").value
        )
        if poll_period <= 0.0:
            raise ExecutionFailure(
                "gripper_contact_poll_period must be positive"
            )
        close_step = float(self.get_parameter("gripper_close_step").value)
        step_pause = float(
            self.get_parameter("gripper_close_step_pause").value
        )
        hold_time = float(
            self.get_parameter("gripper_post_contact_hold_time").value
        )
        contact_timeout = float(
            self.get_parameter("gripper_post_contact_timeout").value
        )
        stability_window = float(
            self.get_parameter("gripper_stability_window").value
        )
        stability_tolerance = float(
            self.get_parameter("gripper_position_stability_tolerance").value
        )
        minimum_pressure_error = float(
            self.get_parameter("gripper_minimum_pressure_error").value
        )
        minimum_holding_effort = float(
            self.get_parameter("gripper_minimum_holding_effort").value
        )
        zero_position_half_gap = float(
            self.get_parameter("gripper_zero_position_half_gap").value
        )
        search_travel = float(
            self.get_parameter("gripper_model_contact_search_travel").value
        )
        pressure_travel = float(
            self.get_parameter("gripper_pressure_travel").value
        )
        if close_step <= 0.0:
            raise ExecutionFailure("gripper_close_step must be positive")
        if step_pause < 0.0:
            raise ExecutionFailure(
                "gripper_close_step_pause cannot be negative"
            )
        if hold_time < 0.0 or contact_timeout <= hold_time:
            raise ExecutionFailure(
                "gripper_post_contact_timeout must exceed the non-negative "
                "gripper_post_contact_hold_time"
            )
        if stability_window <= 0.0 or stability_window > hold_time:
            raise ExecutionFailure(
                "gripper_stability_window must be positive and no longer than "
                "gripper_post_contact_hold_time"
            )
        if stability_tolerance < 0.0:
            raise ExecutionFailure(
                "gripper position stability tolerance cannot be negative"
            )
        if minimum_pressure_error <= 0.0:
            raise ExecutionFailure(
                "gripper_minimum_pressure_error must be positive"
            )
        if minimum_holding_effort <= 0.0:
            raise ExecutionFailure(
                "gripper_minimum_holding_effort must be positive"
            )
        if zero_position_half_gap < 0.0:
            raise ExecutionFailure(
                "gripper_zero_position_half_gap cannot be negative"
            )
        if search_travel <= 0.0 or pressure_travel <= 0.0:
            raise ExecutionFailure(
                "gripper model-search and pressure travel must be positive"
            )

        expected_contact_position = model_gripper_contact_position(
            geometry.grasp_width, zero_position_half_gap
        )
        open_position = float(
            self.get_parameter("gripper_open_position").value
        )
        if expected_contact_position > open_position + stability_tolerance:
            raise ExecutionFailure(
                f"物体模型半径 {geometry.grasp_width / 2.0:.4f} m 超出夹爪"
                f"最大半开口 {zero_position_half_gap + open_position:.4f} m"
            )
        if expected_contact_position < closed_position:
            raise ExecutionFailure(
                "物体模型小于夹爪机械闭合范围，无法建立安全闭合下限"
            )
        model_search_floor = max(
            closed_position, expected_contact_position - search_travel
        )
        self.get_logger().info(
            f"模型闭合参数：物体宽度={geometry.grasp_width:.4f} m，"
            f"半径={geometry.grasp_width / 2.0:.4f} m，理论接触位置="
            f"{expected_contact_position:.5f}，最深搜索位置="
            f"{model_search_floor:.5f}。"
        )

        current_position = self._wait_for_gripper_joint()
        commanded_position = max(current_position, model_search_floor)
        deadline = time.monotonic() + float(
            self.get_parameter("stage_timeout").value
        )
        required_contacts = set(self.GRIPPER_CONTACT_LINKS)
        stable_samples: deque[tuple[float, float]] = deque()
        two_sided_contact_since = None
        first_contact_at = None
        latest_contacts: set[str] = set()
        latest_contact_depths: dict[str, float] = {}
        latest_position = current_position
        latest_effort = 0.0
        last_result = None
        last_position_sample_sequence = -1
        pressure_target = None
        contact_announced = False

        def sample_closure() -> tuple[bool, float]:
            """Retain positions from continuous two-sided contact only."""

            nonlocal contact_announced
            nonlocal first_contact_at
            nonlocal last_position_sample_sequence
            nonlocal latest_contact_depths
            nonlocal latest_contacts
            nonlocal latest_effort
            nonlocal latest_position
            nonlocal pressure_target
            nonlocal two_sided_contact_since

            request_started_at = time.monotonic()
            remaining = deadline - request_started_at
            if remaining <= 0.0:
                raise ExecutionFailure("gripper close timed out")
            if bool(
                self.get_parameter("gripper_require_gazebo_contacts").value
            ):
                (
                    latest_contacts,
                    latest_contact_depths,
                ) = self._gazebo_target_finger_contacts()
                contact_source = "Gazebo 实际"
            else:
                latest_contacts = self._target_finger_contacts(
                    timeout=min(max(poll_period * 4.0, 0.5), remaining)
                )
                latest_contact_depths = {}
                contact_source = "MoveIt 几何"
            now = time.monotonic()
            latest_position, latest_effort = (
                self._measured_gripper_pressure_state()
            )

            if latest_contacts:
                if first_contact_at is None:
                    first_contact_at = now
                if not contact_announced:
                    self.get_logger().info(
                        f"检测到{contact_source}接触："
                        f"{', '.join(sorted(latest_contacts))}；"
                        "继续低速闭合并施加夹持压力。"
                    )
                    contact_announced = True

            if required_contacts.issubset(latest_contacts):
                if pressure_target is None:
                    pressure_basis = min(
                        commanded_position, latest_position
                    )
                    # The model radius is a mandatory minimum closure, not a
                    # stopping point.  Even if an irregular mesh touches one
                    # or both fingers early, first command at least the
                    # radius-derived contact position, then add the requested
                    # squeeze travel.  ``model_search_floor`` remains only the
                    # deepest permitted target for this object.
                    pressure_target = model_gripper_pressure_target(
                        expected_contact_position,
                        pressure_basis,
                        pressure_travel,
                        model_search_floor,
                    )
                    depth_text = ", ".join(
                        f"{link}={depth * 1000.0:.2f} mm"
                        for link, depth in sorted(
                            latest_contact_depths.items()
                        )
                    )
                    self.get_logger().info(
                        "Gazebo 左右夹爪均已接触目标；继续压紧至 "
                        f"joint={pressure_target:.5f}"
                        + (f"（接触深度 {depth_text}）" if depth_text else "")
                        + "，随后保持该位置目标直到抬升及返回结束。"
                    )
                if two_sided_contact_since is None:
                    two_sided_contact_since = now
                    stable_samples.clear()
                if (
                    self._gripper_joint_sample_sequence
                    != last_position_sample_sequence
                ):
                    stable_samples.append(
                        (self._gripper_joint_received_at, latest_position)
                    )
                    last_position_sample_sequence = (
                        self._gripper_joint_sample_sequence
                    )
                cutoff = now - stability_window
                # Keep the last sample at/before the cutoff so the retained
                # window still proves the complete requested duration.
                while (
                    len(stable_samples) > 2
                    and stable_samples[1][0] <= cutoff
                ):
                    stable_samples.popleft()
            else:
                two_sided_contact_since = None
                stable_samples.clear()

            held_long_enough = (
                two_sided_contact_since is not None
                and now - two_sided_contact_since >= hold_time
            )
            position_stable = held_long_enough and gripper_position_is_stable(
                stable_samples,
                stability_window,
                stability_tolerance,
            )
            return position_stable, now

        position_stable = False
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                break
            active_floor = (
                pressure_target
                if pressure_target is not None
                else model_search_floor
            )
            commanded_position = max(
                active_floor, commanded_position - close_step
            )
            handle, result_future = self._start_gripper_command(
                commanded_position, closing=True
            )
            try:
                while not result_future.done():
                    position_stable, unused_now = sample_closure()
                    remaining = max(deadline - time.monotonic(), 0.0)
                    time.sleep(min(poll_period, remaining))
                last_result = self._finish_gripper_command(
                    result_future, closing=True
                )
                position_stable, now = sample_closure()
            except (PlanningFailure, ExecutionFailure):
                if not result_future.done():
                    self._cancel_gripper_command(handle)
                raise

            # Use the measured position in the final decision.  Some controller
            # implementations publish their action result one state cycle
            # earlier than /joint_states.
            measured_result = GripperMotionResult(
                position=latest_position,
                effort=last_result.effort,
                stalled=last_result.stalled,
                reached_goal=last_result.reached_goal,
            )
            if pressure_target is not None and grasp_is_verified(
                measured_result,
                latest_contacts,
                self.GRIPPER_CONTACT_LINKS,
                position_stable=position_stable,
                pressure_target=pressure_target,
                measured_effort=latest_effort,
                minimum_pressure_error=minimum_pressure_error,
                minimum_holding_effort=minimum_holding_effort,
            ):
                self._gripper_hold_position = pressure_target
                self.get_logger().info(
                    "抓取验证通过：Gazebo 确认左右夹爪持续接触目标，且"
                    f"连续 {hold_time:.2f} 秒内关节已稳定停止并保持实测压力"
                    f"（position={latest_position:.5f}, "
                    f"hold_target={pressure_target:.5f}, "
                    f"measured_effort={latest_effort:.3f}, "
                    f"controller_stalled={last_result.stalled}）。"
                )
                return

            pressure_applied = (
                pressure_target is not None
                and gripper_pressure_is_applied(
                    latest_position,
                    pressure_target,
                    latest_effort,
                    minimum_pressure_error,
                    minimum_holding_effort,
                )
            )
            # If both fingers remain in contact but the controller reached an
            # unloaded target, ratchet the target down one more small step.
            # Never pass the object-radius-derived search floor.
            if (
                pressure_target is not None
                and required_contacts.issubset(latest_contacts)
                and not pressure_applied
                and pressure_target > model_search_floor + stability_tolerance
            ):
                previous_target = pressure_target
                pressure_target = max(
                    model_search_floor, pressure_target - close_step
                )
                two_sided_contact_since = None
                stable_samples.clear()
                self.get_logger().info(
                    "双侧接触仍在但实测压力不足；将保持目标从 "
                    f"{previous_target:.5f} 加深至 {pressure_target:.5f}。"
                )

            # Never search past the floor derived from this object's radius.
            # No contact at that point means the observed pose and the Gazebo
            # model disagree; closing to the mechanical limit would only pass
            # through or eject the object.
            if (
                pressure_target is None
                and commanded_position <= model_search_floor
                and first_contact_at is None
            ):
                break
            if (
                first_contact_at is not None
                and now - first_contact_at >= contact_timeout
            ):
                break
            if step_pause > 0.0:
                remaining = max(deadline - time.monotonic(), 0.0)
                time.sleep(min(step_pause, remaining))

        if last_result is None:
            raise ExecutionFailure("抓取验证失败：夹爪闭合超时；禁止抬升。")

        missing = required_contacts - latest_contacts
        if missing:
            reason = (
                "Gazebo 未检测到目标物体与以下夹爪的实际接触："
                + ", ".join(sorted(missing))
            )
        elif pressure_target is None:
            reason = "未建立双侧接触后的压力保持目标"
        elif not position_stable:
            reason = (
                "双侧接触后关节位置仍在变化，或未在验证时间内保持稳定"
            )
        else:
            reason = "夹爪未能形成可验证的持续双侧夹持"
        raise ExecutionFailure(
            f"抓取验证失败：{reason}；禁止抬升"
            f"（position={latest_position:.5f}, "
            f"model_floor={model_search_floor:.5f}, "
            f"measured_effort={latest_effort:.3f}, "
            f"controller_stalled={last_result.stalled}）。"
        )

    def _apply_scene(self, scene: PlanningScene, context: str) -> None:
        request = ApplyPlanningScene.Request()
        request.scene = scene
        timeout = float(self.get_parameter("stage_timeout").value)
        response = self._wait_future(
            self.scene_client.call_async(request), timeout, context
        )
        if not response.success:
            raise PlanningFailure(f"MoveIt rejected planning-scene update: {context}")

    def _add_table(self) -> None:
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.world.collision_objects = [self._table]
        self._apply_scene(scene, "add dining table")
        self._table_added = True

    def _remove_table(self) -> None:
        if self._table is None:
            return
        if not self._table_added:
            self._table = None
            return
        remove = CollisionObject()
        remove.header.frame_id = self.planning_frame
        remove.id = self._table.id
        remove.operation = CollisionObject.REMOVE
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.world.collision_objects = [remove]
        self._apply_scene(scene, "remove dining table")
        self._table_added = False
        self._table = None

    def _add_target_for_contact_check(self) -> None:
        if self._target is None:
            raise PlanningFailure("target collision model is unavailable")
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.world.collision_objects = [copy.deepcopy(self._target)]
        self._apply_scene(scene, "add target for gripper contact check")
        self._target_world_added = True

    def _remove_target_from_world(self) -> None:
        if not self._target_world_added or self._target is None:
            return
        remove = CollisionObject()
        remove.header.frame_id = self.planning_frame
        remove.id = self._target.id
        remove.operation = CollisionObject.REMOVE
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.world.collision_objects = [remove]
        self._apply_scene(scene, "remove ungrasped target")
        self._target_world_added = False

    def _make_target_collision(self, resolved, geometry, target) -> CollisionObject:
        primitive_types = {
            "box": SolidPrimitive.BOX,
            "sphere": SolidPrimitive.SPHERE,
            "cylinder": SolidPrimitive.CYLINDER,
        }
        collision = CollisionObject()
        collision.header.frame_id = self.planning_frame
        collision.id = f"picked_{resolved.canonical_name}"
        collision.type.key = resolved.canonical_name
        collision.pose.position.x, collision.pose.position.y, collision.pose.position.z = target
        if geometry.primitive == "box":
            arm = self._arm_geometry()
            yaw = math.atan2(target[1] - arm.mount_y, target[0] - arm.mount_x)
            collision.pose.orientation.z = math.sin(yaw / 2.0)
            collision.pose.orientation.w = math.cos(yaw / 2.0)
        else:
            collision.pose.orientation.w = 1.0
        shape = SolidPrimitive()
        shape.type = primitive_types[geometry.primitive]
        shape.dimensions = (
            [geometry.approach_depth, geometry.grasp_width, geometry.height]
            if geometry.primitive == "box"
            else list(geometry.dimensions)
        )
        collision.primitives = [shape]
        local_pose = Pose()
        local_pose.orientation.w = 1.0
        collision.primitive_poses = [local_pose]
        collision.operation = CollisionObject.ADD
        return collision

    def _attach_target(self) -> None:
        attached = AttachedCollisionObject()
        attached.link_name = self.end_effector_link
        attached.object = self._target
        attached.touch_links = [
            self.end_effector_link,
            "link5",
            "gripper_left_link",
            "gripper_right_link",
        ]
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [attached]
        scene.allowed_collision_matrix = self._collision_matrix_with_allowed_pair(
            self._target.id, self._table.id
        )
        self._apply_scene(scene, "attach grasped object")
        self._target_world_added = False
        self._target_attached = True

    def _collision_matrix_with_allowed_pair(self, first: str, second: str):
        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        timeout = float(self.get_parameter("stage_timeout").value)
        response = self._wait_future(
            self.get_scene_client.call_async(request),
            timeout,
            "read current allowed-collision matrix",
        )
        return with_allowed_collision_pair(
            response.scene.allowed_collision_matrix, first, second
        )

    def _detach_target(self) -> None:
        if not self._target_attached or self._target is None:
            return
        remove = CollisionObject()
        remove.id = self._target.id
        remove.operation = CollisionObject.REMOVE
        attached = AttachedCollisionObject()
        attached.link_name = self.end_effector_link
        attached.object = remove
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [attached]
        self._apply_scene(scene, "detach grasped object")
        self._target_attached = False

    def _plan_grasp_cycle(
        self,
        detected_target: DetectedTarget,
        resolved,
        geometry,
        expanded: JointSolution,
        folded: JointSolution,
    ) -> GraspPlan:
        """Plan expand/approach/carry/fold for the current base pose."""

        # Keep the arm folded while perception collects stable samples, then
        # refresh the actual start state immediately before planning.
        current = JointSolution(*self._wait_for_current_joints())
        grasp = detected_target.grasp_position
        mode = grasp_mode(resolved)
        self._target = self._make_target_collision(
            resolved, geometry, detected_target.object_center
        )

        self._add_table()
        expand_plans = []
        if not self._joint_pose_reached(current, expanded):
            expand_plans = [self._plan("expand", expanded, current)]

        if mode == "top":
            options = self._top_motion_options(
                grasp, resolved, geometry, expanded.values
            )
            option, approach_plans, fold_plans = self._preplan_top_options(
                options, expanded, folded, geometry
            )
            approach, carry, lift_z = (
                option.approach,
                option.carry,
                option.lift_z,
            )
        else:
            approach, carry, lift_z = self._build_side_motion(
                grasp, resolved, expanded.values
            )
            approach_plans = self._plan_chain("approach", approach, expanded)
            self._plan_chain("carry_preflight", carry, approach[-1])
            fold_plans = [self._plan("fold", folded, approach[-1])]

        return GraspPlan(
            mode=mode,
            grasp=grasp,
            planned_grasp=self._grasp_target_used or grasp,
            approach=approach,
            expand_plans=expand_plans,
            approach_plans=approach_plans,
            carry=carry,
            fold_plans=fold_plans,
            lift_z=lift_z,
        )

    def _acquire_grasp_plan(
        self,
        catalog,
        resolved,
        geometry,
        expanded: JointSolution,
        folded: JointSolution,
    ) -> tuple[DetectedTarget, GraspPlan]:
        """Plan the grasp, moving the base only when planning demands it.

        The robot first tries to grasp exactly where it already stands, so a
        grasp that plans in place never moves the base.  The sequence is:

        ``phase 0``
            plan at the original pose; any planning failure here earns the
            object-aligned docking (二次定位);
        ``phase 1``
            plan at the docked pose; only a *reachability* failure here earns
            the back-off and closer re-dock (三次定位);
        ``phase 2+``
            plan again after each back-off/re-dock, until the budget from
            ``grasp_reach_recovery_attempts`` is spent.

        Docking can stop a few centimetres away from the commanded pose, so the
        refreshed target may still be out of reach even though the planned pose
        validated; backing off restores a run-up and the next clearance step
        docks closer to the object.
        """

        attempts = int(
            self.get_parameter("grasp_reach_recovery_attempts").value
        )
        if attempts < 0:
            raise PlanningFailure(
                "grasp_reach_recovery_attempts cannot be negative"
            )
        backoff = float(
            self.get_parameter("grasp_reach_backoff_distance").value
        )
        maximum_translation = float(
            self.get_parameter("base_reposition_max_translation").value
        )
        if backoff <= 0.0 or backoff >= maximum_translation:
            raise PlanningFailure(
                "grasp_reach_backoff_distance must be positive and below "
                "base_reposition_max_translation"
            )
        clearance_options = self._base_clearance_options()
        can_dock = self._base_reposition_allowed()

        detected_target = self._wait_for_named_target(
            catalog, resolved, geometry
        )
        aligned = False
        if self._alignment_needed(
            detected_target, resolved, geometry, expanded
        ):
            # Off-axis beyond the threshold: align first, then plan.
            detected_target = self._maybe_reposition_base(
                detected_target,
                catalog,
                resolved,
                geometry,
                expanded,
                folded,
            )
            aligned = True
        recoveries = 0
        while True:
            try:
                plan = self._plan_grasp_cycle(
                    detected_target, resolved, geometry, expanded, folded
                )
            except ReachabilityFailure as error:
                if not can_dock:
                    # Plan-only runs and disabled docking must report the
                    # reach failure instead of driving the base.
                    raise
                if not aligned:
                    self.get_logger().warning(
                        f"原始位置抓取规划失败（{error}）；开始底盘二次定位。"
                    )
                    detected_target = self._maybe_reposition_base(
                        detected_target,
                        catalog,
                        resolved,
                        geometry,
                        expanded,
                        folded,
                    )
                    aligned = True
                    continue
                if recoveries >= attempts:
                    raise
                recoveries += 1
                clearance = clearance_options[
                    min(recoveries, len(clearance_options) - 1)
                ]
                self.get_logger().warning(
                    f"二次定位后仍不可达（{error}）；第 {recoveries}/{attempts} 次"
                    f"倒退 {backoff:.2f} m 重新起跑，再做底盘三次定位"
                    f"（桌沿净距 {clearance:.3f} m）。"
                )
                detected_target = self._back_off_and_detect(
                    catalog, resolved, geometry, folded, backoff
                )
                detected_target = self._maybe_reposition_base(
                    detected_target,
                    catalog,
                    resolved,
                    geometry,
                    expanded,
                    folded,
                    clearance_override=clearance,
                )
            except PlanningFailure:
                if not can_dock or aligned:
                    # Only the failure at the original pose earns a docking;
                    # afterwards the error is reported instead of driving on.
                    raise
                self.get_logger().warning(
                    "原始位置抓取规划失败；开始底盘二次定位后重试。"
                )
                detected_target = self._maybe_reposition_base(
                    detected_target,
                    catalog,
                    resolved,
                    geometry,
                    expanded,
                    folded,
                )
                aligned = True
            else:
                if not aligned:
                    self.get_logger().info(
                        "原始位置即可完成抓取规划，直接抓取，不做底盘二次定位。"
                    )
                return detected_target, plan

    def _base_clearance_options(self) -> list[float]:
        try:
            return base_clearance_candidates(
                float(
                    self.get_parameter("base_reposition_table_clearance").value
                ),
                float(
                    self.get_parameter(
                        "base_reposition_min_table_clearance"
                    ).value
                ),
                float(self.get_parameter("base_reposition_retry_step").value),
                int(self.get_parameter("grasp_max_recovery_attempts").value),
            )
        except ValueError as error:
            raise PlanningFailure(str(error)) from error

    def _back_off_and_detect(
        self,
        catalog,
        resolved,
        geometry,
        folded: JointSolution,
        distance: float,
    ) -> DetectedTarget:
        """Reverse away from the table, then re-read the target."""

        frame_id = str(
            self.get_parameter("base_reposition_frame").value
        ).lstrip("/")
        if not frame_id:
            raise PlanningFailure("base_reposition_frame must not be empty")
        base_x, base_y, unused_z, base_yaw = self._base_pose_in_frame(frame_id)
        # Only x/y/yaw drive the goal; the clearance fields describe a docking
        # pose and are unused by a straight retreat.
        retreat = BaseApproachPose(
            x=base_x - distance * math.cos(base_yaw),
            y=base_y - distance * math.sin(base_yaw),
            yaw=base_yaw,
            table_side="",
            table_clearance=0.0,
            object_distance=0.0,
            translation=distance,
        )
        self.get_logger().info(
            f"抓取可达性恢复：底盘沿当前朝向后退出 {distance:.2f} m，"
            "随后重新靠近物体。"
        )
        self._ensure_folded_for_base_reposition(
            JointSolution(*self._wait_for_current_joints()), folded
        )
        # Nav2 owns obstacle avoidance while the base moves, so the table must
        # not stay in MoveIt's scene with the old map -> base_link transform.
        self._remove_table()
        self._navigate_to_base_approach(retreat, frame_id)
        self._wait_for_stopped_base()
        with self._detection_condition:
            self._detection_messages.clear()
        self._table = self._table_collision()
        return self._wait_for_named_target(catalog, resolved, geometry)

    def run_once(self) -> int:
        object_name = str(self.get_parameter("object_name").value).strip()
        if not object_name:
            raise PlanningFailure("object_name was not provided")
        try:
            catalog = ObjectCatalog.from_installed_config()
            resolved = catalog.resolve(object_name)
            geometry = simple_object_geometry(resolved)
        except (ObjectCatalogError, GraspKinematicsError) as error:
            raise PlanningFailure(str(error)) from error

        margin = float(resolved.grasp.get("gripper_opening_margin", 0.0))
        maximum_width = float(self.get_parameter("maximum_grasp_width").value)
        required_width = geometry.grasp_width + margin
        if required_width > maximum_width:
            raise PlanningFailure(
                f"object needs {required_width:.3f} m gripper width, "
                f"limit is {maximum_width:.3f} m"
            )

        self._wait_for_interfaces()
        self._wait_for_stopped_base()
        self._wait_for_current_joints()
        if self.execute_enabled:
            self._wait_for_gripper_joint()
        self._table = self._table_collision()
        self._verify_arm_model(JointSolution(*self._wait_for_current_joints()))
        expanded = self._configured_joint_pose("expanded_joint_positions")
        folded = self._configured_joint_pose("folded_joint_positions")
        self._gazebo_target_model_name = resolved.canonical_name
        detected_target, grasp_plan = self._acquire_grasp_plan(
            catalog, resolved, geometry, expanded, folded
        )
        mode = grasp_plan.mode
        approach = grasp_plan.approach
        carry = grasp_plan.carry
        lift_z = grasp_plan.lift_z
        planned_grasp = grasp_plan.planned_grasp
        expand_plans = grasp_plan.expand_plans
        approach_plans = grasp_plan.approach_plans
        fold_plans = grasp_plan.fold_plans
        self.get_logger().info(
            f"Target {resolved.canonical_name} ({detected_target.tracking_id}, "
            f"confidence={detected_target.confidence:.3f}): YOLO surface="
            f"{detected_target.surface_position}, object center="
            f"{detected_target.object_center}, grasp={planned_grasp}, "
            f"mode={mode}, width={geometry.grasp_width:.3f} m, "
            f"maximum lift z={lift_z:.3f} m"
            + (
                f", top tool pitch={math.degrees(self._tool_pitch_used):.1f} deg"
                if self._tool_pitch_used is not None
                else ""
            )
        )
        grasp_solution = approach[-1]
        if not self.execute_enabled:
            self.get_logger().info(
                "展开、完整抓取及折叠路径规划成功；execute=false，"
                "未向机械臂发送运动命令。"
            )
            self._remove_table()
            return 0

        self._command_gripper(
            float(self.get_parameter("gripper_open_position").value), False
        )
        self._arm_motion_started = True
        self._fold_completed = False
        self._execute_plans(expand_plans)
        self._execute_plans(approach_plans)
        try:
            # The object is added only after the collision-free arm approach;
            # direct gripper control can then use it as a contact probe without
            # invalidating the already executed MoveIt trajectory.
            self._add_target_for_contact_check()
            self._close_gripper_and_verify_grasp(geometry)
            self._attach_target()
        except (PlanningFailure, ExecutionFailure):
            try:
                self._remove_target_from_world()
            except PlanningFailure as cleanup_error:
                self.get_logger().warning(
                    f"Could not remove failed-grasp target: {cleanup_error}"
                )
            try:
                self._command_gripper(
                    float(self.get_parameter("gripper_open_position").value), False
                )
            except ExecutionFailure as cleanup_error:
                self.get_logger().warning(
                    f"Could not reopen gripper after failed grasp: {cleanup_error}"
                )
            raise
        try:
            carry_plans = self._plan_chain("carry", carry)
        except PlanningFailure:
            # The robot is still at the table-height grasp pose, so releasing
            # is safer here than retaining an object after a planning failure.
            self._detach_target()
            self._command_gripper(
                float(self.get_parameter("gripper_open_position").value), False
            )
            raise
        self._carry_and_release(carry_plans)
        self._execute_plans(fold_plans)
        self._fold_completed = True
        self._remove_table()
        self.get_logger().info(
            "最小抓取完成：物体已抬升、返回抓取姿态并松开，机械臂已折叠。"
        )
        return 0

    def _carry_and_release(self, carry_plans: Sequence[PlannedSegment]) -> None:
        """Lift, return and release while the verified squeeze is maintained.

        Once the grasp has been verified the fingers must stay loaded for the
        whole cycle: the pressure hold re-commands the proofed squeeze, the
        lift/return trajectory runs without any grasp check, and a motion
        failure keeps the object instead of dropping or folding it.
        """

        self._start_gripper_pressure_hold()
        self.get_logger().info(
            "开始抬升：直至本次抓取结束前持续对中施加夹持压力，"
            "抬升与放回期间不进行任何夹持检测，也不中断该段轨迹。"
        )
        try:
            self._execute_plans(carry_plans)
        except ExecutionFailure as error:
            # No release and no detach here: opening the gripper in mid-air
            # would drop the object.  Keep squeezing and let the operator see
            # the attachment and the remaining trajectory error.
            self.get_logger().error(
                "抬升/返回执行中断；继续保持夹持压力和末端附着，"
                f"不会在空中松开物体：{error}"
            )
            raise
        self._detach_target()
        self._stop_gripper_pressure_hold()
        self._command_gripper(
            float(self.get_parameter("gripper_open_position").value), False
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ManualMinimalPick()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    exit_code = 1
    recover_fold = False
    try:
        exit_code = node.run_once()
    except PlanningFailure as error:
        node.get_logger().error(f"无法完成规划：{error}")
        exit_code = 2
        recover_fold = True
    except ExecutionFailure as error:
        node.get_logger().error(f"抓取执行失败：{error}")
        exit_code = 3
        recover_fold = True
    except KeyboardInterrupt:
        node.get_logger().warning("抓取被用户中断。")
        exit_code = 130
    finally:
        if recover_fold:
            node.return_to_folded_after_failure()
        if not node._target_attached:
            try:
                node._remove_target_from_world()
            except PlanningFailure as error:
                node.get_logger().warning(
                    f"Could not remove target scene: {error}"
                )
            try:
                node._remove_table()
            except PlanningFailure as error:
                node.get_logger().warning(f"Could not remove table scene: {error}")
        # Stop re-sending before the node is destroyed.  The gripper controller
        # keeps the last commanded squeeze either way, and a thread outliving
        # the node would only fail on a dead client.
        node._stop_gripper_pressure_hold()
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(exit_code)


if __name__ == "__main__":
    main()
