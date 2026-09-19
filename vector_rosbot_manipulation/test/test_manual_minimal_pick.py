import inspect
import math
import time
from types import SimpleNamespace

from geometry_msgs.msg import Pose
from moveit_msgs.msg import AllowedCollisionEntry, AllowedCollisionMatrix
from moveit_msgs.msg import CollisionObject, RobotTrajectory
import pytest
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectoryPoint
from vector_rosbot_interfaces.msg import DetectedObject, DetectedObjectArray

from vector_rosbot_manipulation.grasp_kinematics import (
    ArmGeometry,
    ArmReachError,
    GraspKinematicsError,
    JointSolution,
    SimpleObjectGeometry,
)

from vector_rosbot_manipulation.manual_minimal_pick import (
    ExecutionFailure,
    GripperMotionResult,
    GripperPressureHold,
    InsufficientLiftFailure,
    ManualMinimalPick,
    PlanningFailure,
    ReachabilityFailure,
    TopMotionOption,
    base_clearance_candidates,
    contacting_target_fingers,
    execution_timeout,
    gazebo_collision_matches_model,
    gripper_pressure_is_applied,
    gripper_position_is_stable,
    grasp_is_verified,
    model_gripper_contact_position,
    model_gripper_pressure_target,
    effective_lift_requirement,
    planned_trajectory_seconds,
    reach_or_planning_failure,
    table_approach_pose,
    with_allowed_collision_pair,
)


class TargetHarness:
    planning_frame = "base_link"
    _table_geometry = ManualMinimalPick._table_geometry
    _validate_tabletop_footprint = ManualMinimalPick._validate_tabletop_footprint
    _detection_to_target = ManualMinimalPick._detection_to_target
    _arm_geometry = ManualMinimalPick._arm_geometry

    def __init__(self):
        shape = SolidPrimitive()
        shape.type = SolidPrimitive.BOX
        shape.dimensions = [1.0, 1.0, 0.03]
        pose = Pose()
        pose.position.x = 0.35
        pose.position.z = 0.765
        pose.orientation.w = 1.0
        self._table = CollisionObject()
        self._table.primitives = [shape]
        self._table.primitive_poses = [pose]
        self.parameters = {
            "detection_surface_height_tolerance": 0.08,
            "detection_pose_reference": "front_surface",
            "minimum_grasp_height_above_table": 0.025,
            "table_xy_tolerance": 0.03,
            "arm_mount_x": -0.10,
            "arm_mount_y": 0.0,
            "arm_shoulder_z": 0.6559,
            "arm_upper_x": 0.0672,
            "arm_upper_z": 0.3584,
            "arm_forearm_length": 0.3472,
            "arm_tool_length": 0.252,
            "joint_limit_margin": 0.01,
        }

    def get_parameter(self, name):
        return SimpleNamespace(value=self.parameters[name])

    def _lookup_transform(self, source_frame, stamp=None, timeout=None):
        assert source_frame == self.planning_frame
        return None


class JointPoseHarness:
    JOINT_NAMES = ManualMinimalPick.JOINT_NAMES
    _arm_geometry = ManualMinimalPick._arm_geometry
    _configured_joint_pose = ManualMinimalPick._configured_joint_pose
    _joint_pose_reached = ManualMinimalPick._joint_pose_reached

    def __init__(self):
        self.parameters = {
            "arm_mount_x": -0.11,
            "arm_mount_y": 0.0,
            "arm_shoulder_z": 0.6559,
            "arm_upper_x": 0.0672,
            "arm_upper_z": 0.3584,
            "arm_forearm_length": 0.3472,
            "arm_tool_length": 0.252,
            "joint_limit_margin": 0.01,
            "joint_goal_tolerance": 0.01,
            "folded_joint_positions": [
                math.radians(0.0),
                math.radians(-84.0),
                math.radians(80.0),
                math.radians(28.0),
            ],
        }

    def get_parameter(self, name):
        return SimpleNamespace(value=self.parameters[name])


class MotionHarness:
    """Exercise the side/top motion builder without a ROS graph."""

    _arm_geometry = ManualMinimalPick._arm_geometry
    _table_geometry = ManualMinimalPick._table_geometry
    _approach_distance = ManualMinimalPick._approach_distance
    _build_motion = ManualMinimalPick._build_motion
    _build_side_motion = ManualMinimalPick._build_side_motion
    _build_top_motion = ManualMinimalPick._build_top_motion
    _top_motion_options = ManualMinimalPick._top_motion_options
    _select_top_motion = ManualMinimalPick._select_top_motion
    _top_grasp_target = ManualMinimalPick._top_grasp_target
    _top_tool_pitch_candidates = ManualMinimalPick._top_tool_pitch_candidates
    _plan_pitched_motion = ManualMinimalPick._plan_pitched_motion
    _finish_motion = ManualMinimalPick._finish_motion

    def __init__(self):
        shape = SolidPrimitive()
        shape.type = SolidPrimitive.BOX
        shape.dimensions = [1.0, 1.0, 0.03]
        pose = Pose()
        pose.position.x = 0.35
        pose.position.z = 0.765
        pose.orientation.w = 1.0
        self._table = CollisionObject()
        self._table.primitives = [shape]
        self._table.primitive_poses = [pose]
        self._tool_pitch_used = None
        self._grasp_target_used = None
        self.messages = []
        self.parameters = {
            "arm_mount_x": -0.11,
            "arm_mount_y": 0.0,
            "arm_shoulder_z": 0.6559,
            "arm_upper_x": 0.0672,
            "arm_upper_z": 0.3584,
            "arm_forearm_length": 0.3472,
            "arm_tool_length": 0.252,
            "joint_limit_margin": 0.01,
            "approach_distance": 0.06,
            "cartesian_step": 0.02,
            "top_approach_clearance": 0.02,
            "top_gripper_forward_overhang": 0.042,
            "top_gripper_half_height": 0.058,
            "top_table_clearance": 0.005,
            "top_grasp_min_tool_pitch": math.radians(40.0),
            "top_grasp_max_tool_pitch": math.radians(60.0),
            "lift_ceiling_z": 1.10,
            "lift_sample_step": 0.01,
            "lift_limit_margin_z": 0.01,
            "minimum_lift_distance": 0.05,
            "adaptive_grasp_recovery_enabled": True,
            "minimum_safe_lift_distance": 0.01,
        }

    def get_parameter(self, name):
        return SimpleNamespace(value=self.parameters[name])

    def get_logger(self):
        return SimpleNamespace(
            info=self.messages.append, warning=self.messages.append
        )


def test_reach_recovery_candidates_move_closer_without_crossing_safety_floor():
    assert base_clearance_candidates(0.50, 0.46, 0.02, 3) == pytest.approx(
        [0.50, 0.48, 0.46]
    )


def test_reach_recovery_candidates_clamp_a_step_that_overshoots_the_floor():
    assert base_clearance_candidates(0.50, 0.46, 0.03, 5) == pytest.approx(
        [0.50, 0.47, 0.46]
    )


def test_reach_recovery_candidates_keep_the_preferred_pose_alone_at_zero_retries():
    assert base_clearance_candidates(0.50, 0.46, 0.02, 0) == pytest.approx([0.50])


def test_reach_recovery_candidates_reject_an_inverted_safety_floor():
    with pytest.raises(ValueError, match="cannot exceed preferred"):
        base_clearance_candidates(0.46, 0.50, 0.02, 3)

    with pytest.raises(ValueError, match="retry step must be positive"):
        base_clearance_candidates(0.50, 0.46, 0.0, 3)


def test_lift_recovery_lowers_requirement_to_available_safe_height():
    assert effective_lift_requirement(0.05, 0.032, 0.01, True) == pytest.approx(
        0.032
    )


def test_lift_recovery_keeps_the_preferred_height_when_the_arm_can_reach_it():
    assert effective_lift_requirement(0.05, 0.05, 0.01, True) == pytest.approx(
        0.05
    )
    assert effective_lift_requirement(0.05, 0.08, 0.01, True) == pytest.approx(
        0.05
    )


def test_lift_recovery_never_crosses_hard_safety_floor():
    with pytest.raises(PlanningFailure, match="hard safety minimum"):
        effective_lift_requirement(0.05, 0.008, 0.01, True)


def test_finish_motion_adapts_the_required_lift_to_the_arm_ceiling():
    harness = MotionHarness()
    target = (0.25, 0.0, 0.80)

    approach, trajectory, lift_z = harness._finish_motion(
        [], [], None, target, target[2] + 0.032
    )

    assert approach == []
    assert lift_z == pytest.approx(target[2] + 0.032)
    assert any("抬升高度优化" in message for message in harness.messages)


def test_finish_motion_rejects_a_lift_below_the_hard_safety_floor():
    harness = MotionHarness()

    with pytest.raises(InsufficientLiftFailure, match="hard safety minimum"):
        harness._finish_motion([], [], None, (0.25, 0.0, 0.80), 0.80 + 0.008)


def test_finish_motion_keeps_the_configured_lift_without_adaptive_recovery():
    harness = MotionHarness()
    harness.parameters["adaptive_grasp_recovery_enabled"] = False

    with pytest.raises(InsufficientLiftFailure, match="below the required"):
        harness._finish_motion([], [], None, (0.25, 0.0, 0.80), 0.80 + 0.032)


def top_object():
    return SimpleNamespace(
        canonical_name="apple",
        grasp={"preferred_mode": "top"},
    )


class ModelCheckHarness:
    """Exercise the analytic-model-versus-TF guard."""

    end_effector_link = "end_effector_link"
    _arm_geometry = ManualMinimalPick._arm_geometry
    _verify_arm_model = ManualMinimalPick._verify_arm_model

    def __init__(self, measured):
        self._measured = measured
        self.messages = []
        self.parameters = {
            "arm_mount_x": -0.11,
            "arm_mount_y": 0.0,
            "arm_shoulder_z": 0.6559,
            "arm_upper_x": 0.0672,
            "arm_upper_z": 0.3584,
            "arm_forearm_length": 0.3472,
            "arm_tool_length": 0.252,
            "joint_limit_margin": 0.01,
            "arm_model_tolerance": 0.01,
        }

    def get_parameter(self, name):
        return SimpleNamespace(value=self.parameters[name])

    def get_logger(self):
        return SimpleNamespace(info=self.messages.append, warning=self.messages.append)

    def _lookup_transform(self, source_frame, stamp=None, timeout=None):
        if self._measured is None:
            raise PlanningFailure("no end-effector transform")
        x, y, z = self._measured
        return SimpleNamespace(
            translation=SimpleNamespace(x=x, y=y, z=z)
        )


class TopPlanningFallbackHarness:
    _preplan_top_options = ManualMinimalPick._preplan_top_options
    _select_top_motion = ManualMinimalPick._select_top_motion

    def __init__(self):
        self._tool_pitch_used = None
        self._grasp_target_used = None
        self.infos = []
        self.warnings = []

    def get_parameter(self, name):
        assert name == "top_grasp_max_tool_pitch"
        return SimpleNamespace(value=math.radians(60.0))

    def get_logger(self):
        return SimpleNamespace(
            info=self.infos.append,
            warning=self.warnings.append,
        )

    def _plan_chain(self, prefix, targets, start=None):
        if prefix == "approach" and targets[0].tool_pitch > math.radians(55.0):
            raise PlanningFailure("synthetic table collision")
        return [f"{prefix}_plan"]

    def _plan(self, label, target, start):
        return f"{label}_plan"


def side_object():
    return SimpleNamespace(
        canonical_name="coke_can",
        grasp={"preferred_mode": "side"},
    )


FLAT_GEOMETRY = SimpleObjectGeometry(
    "box", (0.073, 0.085, 0.028), 0.028, 0.073, 0.085, 0.014
)


def test_table_approach_slides_along_current_edge_and_keeps_clearance():
    # The production dining table is rotated 90 degrees.  Its local +X edge is
    # the north edge used by dining_table_approach.  Moving an object west/east
    # should only slide the base along that edge, not pull it closer.
    approach = table_approach_pose(
        table_center=(3.7, 4.0),
        table_yaw=math.pi / 2.0,
        table_dimensions=(0.5, 1.2),
        object_position=(3.95, 4.10),
        current_base=(3.70, 4.753, -math.pi / 2.0),
        table_clearance=0.50,
    )

    assert approach.table_side == "x+"
    assert approach.x == pytest.approx(3.95)
    assert approach.y == pytest.approx(4.75)
    assert approach.yaw == pytest.approx(-math.pi / 2.0)
    assert approach.table_clearance == pytest.approx(0.50)
    assert approach.object_distance == pytest.approx(0.65)
    assert approach.translation == pytest.approx(0.25, abs=1e-3)


def test_table_approach_travel_grows_as_the_clearance_shrinks():
    """A closer reach retry always asks for a longer drive than the preferred one.

    ``_maybe_reposition_base`` therefore checks the travel limit on the
    preferred clearance only: once that pose is out of the local-reposition
    budget, no closer retry can bring the drive back inside it.
    """

    translations = [
        table_approach_pose(
            table_center=(0.0, 0.0),
            table_yaw=0.0,
            table_dimensions=(1.2, 0.8),
            object_position=(0.0, 0.30),
            current_base=(1.29, 0.30, 0.0),
            table_clearance=clearance,
        ).translation
        for clearance in (0.50, 0.48, 0.46)
    ]

    assert translations[0] < translations[1] < translations[2]


def test_table_approach_keeps_the_waypoint_side_near_a_corner():
    approach = table_approach_pose(
        table_center=(0.0, 0.0),
        table_yaw=0.0,
        table_dimensions=(1.0, 2.0),
        object_position=(0.1, 0.8),
        current_base=(0.4, 1.4, 0.0),
        table_clearance=0.5,
    )

    # The waypoint is closer to the +Y segment than to the +X segment.
    assert approach.table_side == "y+"
    assert (approach.x, approach.y) == pytest.approx((0.1, 1.5))
    assert approach.object_distance == pytest.approx(0.7)


def test_target_table_permission_preserves_robot_collision_matrix():
    original = AllowedCollisionMatrix()
    original.entry_names = ["link2", "link3"]
    original.entry_values = [
        AllowedCollisionEntry(enabled=[False, True]),
        AllowedCollisionEntry(enabled=[True, False]),
    ]

    updated = with_allowed_collision_pair(
        original, "picked_tomato_soup_can", "dining_table_surface"
    )

    assert original.entry_names == ["link2", "link3"]
    assert updated.entry_names == [
        "link2",
        "link3",
        "picked_tomato_soup_can",
        "dining_table_surface",
    ]
    assert updated.entry_values[0].enabled[1]
    assert updated.entry_values[1].enabled[0]
    assert updated.entry_values[2].enabled[3]
    assert updated.entry_values[3].enabled[2]


def test_target_contact_filter_uses_only_the_two_finger_collision_links():
    contacts = [
        SimpleNamespace(
            contact_body_1="picked_apple",
            contact_body_2="gripper_left_link",
        ),
        SimpleNamespace(
            contact_body_1="gripper_right_link",
            contact_body_2="picked_apple",
        ),
        SimpleNamespace(
            contact_body_1="picked_apple",
            contact_body_2="link5",
        ),
        SimpleNamespace(
            contact_body_1="gripper_left_link",
            contact_body_2="dining_table_surface",
        ),
    ]

    touching = contacting_target_fingers(
        contacts,
        "picked_apple",
        ("gripper_left_link", "gripper_right_link"),
    )

    assert touching == {"gripper_left_link", "gripper_right_link"}


@pytest.mark.parametrize(
    (
        "stalled",
        "reached_goal",
        "position",
        "measured_effort",
        "stable",
        "contacts",
        "expected",
    ),
    [
        (
            True,
            False,
            -0.004,
            -3.0,
            True,
            {"gripper_left_link", "gripper_right_link"},
            True,
        ),
        # Reaching or passing the target removes the position-loop error, so a
        # stable position alone is not evidence of sustained squeeze pressure.
        (
            False,
            True,
            -0.006,
            -3.0,
            True,
            {"gripper_left_link", "gripper_right_link"},
            False,
        ),
        (
            True,
            False,
            -0.004,
            -3.0,
            False,
            {"gripper_left_link", "gripper_right_link"},
            False,
        ),
        (True, False, -0.004, -3.0, True, {"gripper_left_link"}, False),
        (
            False,
            True,
            -0.004,
            -3.0,
            True,
            {"gripper_left_link", "gripper_right_link"},
            True,
        ),
        (
            True,
            False,
            -0.004,
            -0.2,
            True,
            {"gripper_left_link", "gripper_right_link"},
            False,
        ),
    ],
)
def test_verified_grasp_requires_two_sided_stable_pressure(
    stalled,
    reached_goal,
    position,
    measured_effort,
    stable,
    contacts,
    expected,
):
    result = GripperMotionResult(
        position=position,
        effort=5.0,
        stalled=stalled,
        reached_goal=reached_goal,
    )

    assert grasp_is_verified(
        result,
        contacts,
        ("gripper_left_link", "gripper_right_link"),
        position_stable=stable,
        pressure_target=-0.005,
        measured_effort=measured_effort,
        minimum_pressure_error=0.0005,
        minimum_holding_effort=1.0,
    ) is expected


def test_gripper_pressure_requires_both_loaded_error_and_measured_effort():
    assert gripper_pressure_is_applied(-0.004, -0.005, -3.0, 0.0005, 1.0)
    assert not gripper_pressure_is_applied(
        -0.0048, -0.005, -3.0, 0.0005, 1.0
    )
    assert not gripper_pressure_is_applied(
        -0.004, -0.005, -0.2, 0.0005, 1.0
    )


def test_gripper_position_stability_requires_full_quiet_window():
    quiet = [(0.0, -0.00400), (0.25, -0.00408), (0.50, -0.00395)]
    drifting = [(0.0, -0.0040), (0.25, -0.0044), (0.50, -0.0048)]
    too_short = [(0.25, -0.00400), (0.50, -0.00405)]

    assert gripper_position_is_stable(quiet, 0.5, 0.0002)
    assert not gripper_position_is_stable(drifting, 0.5, 0.0002)
    assert not gripper_position_is_stable(too_short, 0.5, 0.0002)


def test_model_radius_sets_gripper_contact_position():
    # A 66 mm can has radius 33 mm.  At the actual TCP fingertip section,
    # each jaw inner face is 42 mm from centre at q=0, so expected contact is
    # q = 33 - 42 = -9 mm.
    assert model_gripper_contact_position(0.066, 0.042) == pytest.approx(
        -0.009
    )


def test_pressure_target_always_reaches_model_radius_then_squeezes():
    expected_contact = -0.009
    deepest_search = -0.015

    # Early irregular-mesh contact still closes to the radius-derived target.
    assert model_gripper_pressure_target(
        expected_contact, 0.0, 0.003, deepest_search
    ) == pytest.approx(expected_contact)
    # Contact at the expected radius adds the configured pressure travel.
    assert model_gripper_pressure_target(
        expected_contact, expected_contact, 0.003, deepest_search
    ) == pytest.approx(-0.012)
    # A late contact is allowed to load the fingers, but never passes the
    # object-specific deepest search bound.
    assert model_gripper_pressure_target(
        expected_contact, -0.014, 0.003, deepest_search
    ) == pytest.approx(deepest_search)


@pytest.mark.parametrize(
    ("collision", "model", "expected"),
    [
        ("coke_can::link::collision", "coke_can", True),
        ("apple_clone_0::link::collision", "apple", True),
        ("apple_2::link::collision", "apple", True),
        ("dinning_table_3::link::collision", "apple", False),
        ("rosbot::gripper_left_link::collision", "apple", False),
    ],
)
def test_gazebo_collision_matches_requested_model(collision, model, expected):
    assert gazebo_collision_matches_model(collision, model) is expected


def test_folded_pose_matches_configured_angles():
    pose = JointPoseHarness()._configured_joint_pose("folded_joint_positions")

    assert pose.values == pytest.approx(
        (
            math.radians(0.0),
            math.radians(-84.0),
            math.radians(80.0),
            math.radians(28.0),
        )
    )


def test_configured_pose_rejects_wrong_joint_count():
    harness = JointPoseHarness()
    harness.parameters["folded_joint_positions"] = [0.0, -1.0, 0.7]

    with pytest.raises(PlanningFailure, match="exactly 4"):
        harness._configured_joint_pose("folded_joint_positions")


def test_joint_pose_reached_uses_configured_tolerance():
    harness = JointPoseHarness()
    target = JointSolution(0.0, -1.0, 0.7, 0.3)

    assert harness._joint_pose_reached(
        JointSolution(0.009, -1.0, 0.7, 0.3), target
    )
    assert not harness._joint_pose_reached(
        JointSolution(0.011, -1.0, 0.7, 0.3), target
    )


def test_detection_surface_is_converted_to_tabletop_object_and_grasp_centres():
    message = DetectedObjectArray()
    message.header.frame_id = "base_link"
    detected = DetectedObject()
    detected.tracking_id = "tomato_soup_can_9"
    detected.confidence = 0.97
    detected.pose.position.x = 0.20
    detected.pose.position.z = 0.83
    geometry = SimpleObjectGeometry(
        "cylinder", (0.101, 0.033), 0.101, 0.066, 0.066, 0.0505
    )

    target = TargetHarness()._detection_to_target(message, detected, geometry)

    assert target.surface_position == pytest.approx((0.20, 0.0, 0.83))
    assert target.object_center == pytest.approx((0.233, 0.0, 0.8305))
    assert target.grasp_position == pytest.approx(target.object_center)


def test_low_object_center_and_safe_grasp_height_are_kept_separate():
    message = DetectedObjectArray()
    message.header.frame_id = "base_link"
    detected = DetectedObject()
    detected.pose.position.x = 0.20
    detected.pose.position.z = 0.79
    geometry = SimpleObjectGeometry(
        "cylinder", (0.033, 0.0425), 0.033, 0.085, 0.085, 0.0165
    )

    target = TargetHarness()._detection_to_target(message, detected, geometry)

    assert target.object_center[2] == pytest.approx(0.7965)
    assert target.grasp_position[2] == pytest.approx(0.805)


def test_side_profile_keeps_the_horizontal_approach():
    harness = MotionHarness()
    target = (0.30, 0.0, 0.8162)
    approach, carry, lift_z = harness._build_motion(
        target, (0.0, -1.0, 0.7, 0.3), side_object(), FLAT_GEOMETRY
    )
    arm = harness._arm_geometry()

    assert harness._tool_pitch_used is None
    assert lift_z > target[2]
    for solution in approach:
        pose = arm.forward(solution)
        assert pose[2] == pytest.approx(target[2])
        assert solution.tool_pitch == pytest.approx(0.0)
    # The side approach arrives along the radial direction.
    assert arm.forward(approach[0])[0] < target[0]


def test_top_profile_approaches_from_the_upper_side():
    harness = MotionHarness()
    target = (0.14, 0.0, 0.805)
    approach, carry, lift_z = harness._build_motion(
        target, (0.0, -1.0, 0.7, 0.3), top_object(), FLAT_GEOMETRY
    )
    arm = harness._arm_geometry()

    # The tool stays inside the configured 40..60 deg band, never vertical.
    assert harness._tool_pitch_used is not None
    assert (
        math.radians(40.0)
        <= harness._tool_pitch_used
        <= math.radians(60.0) + 1e-9
    )
    assert harness._tool_pitch_used < math.pi / 2.0
    grasp_target = harness._grasp_target_used
    assert grasp_target is not None
    assert grasp_target[2] > target[2]

    pregrasp = arm.forward(approach[0])
    # The pre-grasp sits inward (towards the base) and above the object, and
    # every approach waypoint stays on the tool-axis line through the target.
    assert pregrasp[0] < target[0]
    assert pregrasp[2] > target[2]
    rise = pregrasp[2] - grasp_target[2]
    run = grasp_target[0] - pregrasp[0]
    assert math.atan2(rise, run) == pytest.approx(
        harness._tool_pitch_used, abs=1e-6
    )
    for solution in approach:
        pose = arm.forward(solution)
        assert pose[1] == pytest.approx(target[1], abs=1e-9)
        assert solution.tool_pitch == pytest.approx(harness._tool_pitch_used, abs=1e-9)
        offset = (
            pose[0] - pregrasp[0],
            pose[1] - pregrasp[1],
            pose[2] - pregrasp[2],
        )
        length = math.dist(pregrasp, pose)
        if length > 1e-9:
            unit = tuple(value / length for value in offset)
            assert unit == pytest.approx(
                (
                    math.cos(harness._tool_pitch_used),
                    0.0,
                    -math.sin(harness._tool_pitch_used),
                ),
                abs=1e-6,
            )
    assert arm.forward(approach[-1]) == pytest.approx(grasp_target, abs=1e-8)
    assert lift_z > grasp_target[2] + 0.05

    table_top = 0.78
    lowest_gripper_z = grasp_target[2] - (
        harness.parameters["top_gripper_forward_overhang"]
        * math.sin(harness._tool_pitch_used)
        + harness.parameters["top_gripper_half_height"]
        * math.cos(harness._tool_pitch_used)
    )
    assert lowest_gripper_z >= (
        table_top + harness.parameters["top_table_clearance"] - 1e-9
    )


def test_top_profile_reports_an_unreachable_object():
    harness = MotionHarness()
    with pytest.raises(PlanningFailure, match="no top grasp pose inside"):
        harness._build_motion(
            (0.80, 0.0, 0.805), (0.0, -1.0, 0.7, 0.3), top_object(), FLAT_GEOMETRY
        )


def test_taller_objects_select_a_shallower_top_angle():
    """The 40..60 deg band is walked steepest-first, so height decides."""

    flat = SimpleObjectGeometry(
        "box", (0.073, 0.085, 0.028), 0.028, 0.073, 0.085, 0.014
    )
    tall = SimpleObjectGeometry(
        "box", (0.05, 0.097, 0.082), 0.082, 0.05, 0.097, 0.041
    )

    angles = []
    for geometry in (flat, tall):
        harness = MotionHarness()
        grasp_z = max(0.78 + geometry.center_offset_z, 0.805)
        harness._build_motion(
            (0.25, 0.0, grasp_z),
            (0.0, -1.0, 0.7, 0.3),
            top_object(),
            geometry,
        )
        angles.append(harness._tool_pitch_used)

    assert angles[0] == pytest.approx(math.radians(60.0))
    assert angles[1] <= angles[0]
    assert math.radians(40.0) <= angles[1]


def test_top_pitch_candidates_are_steepest_first_inside_the_band():
    harness = MotionHarness()
    candidates = harness._top_tool_pitch_candidates()

    assert candidates[0] == pytest.approx(math.radians(60.0))
    assert candidates[-1] == pytest.approx(math.radians(40.0))
    assert all(
        left > right for left, right in zip(candidates, candidates[1:])
    )
    assert all(
        math.radians(40.0) <= pitch <= math.radians(60.0)
        for pitch in candidates
    )


def test_top_pitch_parameters_are_validated():
    harness = MotionHarness()
    harness.parameters["top_grasp_min_tool_pitch"] = math.radians(70.0)
    with pytest.raises(PlanningFailure, match="must not exceed"):
        harness._top_tool_pitch_candidates()

    harness = MotionHarness()
    harness.parameters["top_grasp_max_tool_pitch"] = math.pi / 2.0
    with pytest.raises(PlanningFailure, match="within"):
        harness._top_tool_pitch_candidates()

    harness = MotionHarness()
    harness.parameters["top_grasp_max_tool_pitch"] = math.radians(50.0)
    harness.parameters["top_grasp_min_tool_pitch"] = math.radians(50.0)
    assert harness._top_tool_pitch_candidates() == pytest.approx(
        [math.radians(50.0)]
    )


def test_moveit_preflight_falls_back_to_a_shallower_top_pitch():
    def option(degrees):
        pitch = math.radians(degrees)
        joints = JointSolution(0.0, 0.0, 0.0, pitch)
        return TopMotionOption(
            pitch,
            (0.3, 0.0, 0.85),
            (joints,),
            (joints,),
            0.95,
        )

    harness = TopPlanningFallbackHarness()
    selected, approach_plans, fold_plans = harness._preplan_top_options(
        [option(60.0), option(50.0)],
        JointSolution(0.0, -1.0, 0.7, 0.3),
        JointSolution(0.0, -1.4, 1.3, 0.5),
        FLAT_GEOMETRY,
    )

    assert selected.tool_pitch == pytest.approx(math.radians(50.0))
    assert approach_plans == ["approach_plan"]
    assert fold_plans == ["fold_plan"]
    assert harness._tool_pitch_used == pytest.approx(math.radians(50.0))
    assert any("60.0 deg failed" in message for message in harness.warnings)


def test_arm_model_check_accepts_the_configured_geometry():
    arm = ArmGeometry()
    current = JointSolution(
        0.0, -1.4660765716752369, 1.3962634015954636, 0.4886921905584123
    )
    harness = ModelCheckHarness(measured=arm.forward(current))

    harness._verify_arm_model(current)

    assert any("校验通过" in message for message in harness.messages)


def test_arm_model_check_rejects_a_stale_analytic_model():
    # A model without the link3/link4 extension puts the same joints elsewhere.
    stale = ArmGeometry(upper_x=0.048, upper_z=0.256, forearm_length=0.248)
    current = JointSolution(
        0.0, -1.4660765716752369, 1.3962634015954636, 0.4886921905584123
    )
    harness = ModelCheckHarness(measured=stale.forward(current))

    with pytest.raises(PlanningFailure, match="analytic arm model"):
        harness._verify_arm_model(current)


def test_arm_model_check_only_warns_without_tf():
    harness = ModelCheckHarness(measured=None)

    harness._verify_arm_model(
        JointSolution(0.0, -1.0, 0.7, 0.3)
    )

    assert any("Cannot verify" in message for message in harness.messages)


class FakeActionFuture:
    def __init__(self, value):
        self._value = value

    def result(self):
        return self._value

    def add_done_callback(self, callback):
        callback(self)


class FakeGripperClient:
    """Record squeeze commands without a controller in the graph."""

    def __init__(self):
        self.goals = []

    def send_goal_async(self, goal):
        self.goals.append(goal)
        return FakeActionFuture(SimpleNamespace(accepted=True))


class PressureHoldHarness:
    """Bind the real pressure-hold wiring to a fake gripper action client."""

    _send_gripper_pressure_command = (
        ManualMinimalPick._send_gripper_pressure_command
    )
    _on_pressure_command_sent = ManualMinimalPick._on_pressure_command_sent
    _on_gripper_pressure_hold_error = (
        ManualMinimalPick._on_gripper_pressure_hold_error
    )
    _start_gripper_pressure_hold = ManualMinimalPick._start_gripper_pressure_hold
    _stop_gripper_pressure_hold = ManualMinimalPick._stop_gripper_pressure_hold

    def __init__(self):
        self.gripper_client = FakeGripperClient()
        self._gripper_hold_position = 0.0035
        self._gripper_pressure_hold = None
        self.parameters = {
            "gripper_max_effort": 5.0,
            "gripper_pressure_hold_enabled": True,
            "gripper_pressure_hold_period": 0.01,
        }

    def get_parameter(self, name):
        return SimpleNamespace(value=self.parameters[name])

    def get_logger(self):
        return SimpleNamespace(
            info=lambda *args, **kwargs: None,
            warning=lambda *args, **kwargs: None,
        )


def test_pressure_hold_resends_the_verified_squeeze_continuously():
    harness = PressureHoldHarness()

    harness._start_gripper_pressure_hold()
    try:
        deadline = time.monotonic() + 3.0
        while (
            len(harness.gripper_client.goals) < 3
            and time.monotonic() < deadline
        ):
            time.sleep(0.005)
        assert len(harness.gripper_client.goals) >= 3
        assert all(
            goal.command.position == pytest.approx(0.0035)
            and goal.command.max_effort == pytest.approx(5.0)
            for goal in harness.gripper_client.goals
        )
    finally:
        harness._stop_gripper_pressure_hold()

    assert harness._gripper_pressure_hold is None
    sent = len(harness.gripper_client.goals)
    time.sleep(0.05)
    assert len(harness.gripper_client.goals) == sent


def test_pressure_hold_requires_a_verified_target():
    harness = PressureHoldHarness()
    harness._gripper_hold_position = None

    with pytest.raises(ExecutionFailure, match="verified pressure target"):
        harness._start_gripper_pressure_hold()


def test_pressure_hold_can_be_disabled():
    harness = PressureHoldHarness()
    harness.parameters["gripper_pressure_hold_enabled"] = False

    harness._start_gripper_pressure_hold()
    time.sleep(0.03)

    assert harness.gripper_client.goals == []
    assert harness._gripper_pressure_hold is None


def test_pressure_hold_keeps_retrying_after_a_send_failure():
    attempts = []
    errors = []

    def failing_send(position, effort):
        attempts.append((position, effort))
        raise RuntimeError("controller busy")

    hold = GripperPressureHold(
        0.0035, 5.0, 0.01, failing_send, errors.append
    )

    hold.start()
    try:
        deadline = time.monotonic() + 3.0
        while len(attempts) < 3 and time.monotonic() < deadline:
            time.sleep(0.005)
        assert len(attempts) >= 3
    finally:
        assert hold.stop()

    assert hold.resends == 0
    assert hold.failures >= 3
    assert errors


def test_pressure_hold_rejects_an_invalid_period():
    with pytest.raises(ValueError, match="period must be positive"):
        GripperPressureHold(0.0035, 5.0, 0.0, lambda position, effort: None)


def test_pressure_hold_stop_is_idempotent():
    hold = GripperPressureHold(0.0035, 5.0, 0.01, lambda p, e: None)

    hold.start()
    assert hold.stop()
    assert hold.stop()


class CarryHarness:
    """Exercise the post-verification carry policy without MoveIt."""

    _carry_and_release = ManualMinimalPick._carry_and_release

    def __init__(self):
        self.events = []
        self.fail_carry = False
        self.parameters = {"gripper_open_position": 0.038}

    def get_parameter(self, name):
        return SimpleNamespace(value=self.parameters[name])

    def get_logger(self):
        return SimpleNamespace(
            info=lambda *args, **kwargs: None,
            error=lambda *args, **kwargs: None,
        )

    def _start_gripper_pressure_hold(self):
        self.events.append("hold_start")

    def _stop_gripper_pressure_hold(self):
        self.events.append("hold_stop")

    def _detach_target(self):
        self.events.append("detach")

    def _command_gripper(self, position, closing):
        self.events.append(("gripper", closing, position))

    def _execute_plans(self, plans):
        self.events.append("carry")
        if self.fail_carry:
            raise ExecutionFailure("controller aborted the lift")


def test_carry_holds_pressure_until_the_object_is_released():
    harness = CarryHarness()

    harness._carry_and_release(["lift", "return"])

    assert harness.events == [
        "hold_start",
        "carry",
        "detach",
        "hold_stop",
        ("gripper", False, 0.038),
    ]


def test_interrupted_carry_keeps_the_grasp_and_never_opens_mid_air():
    harness = CarryHarness()
    harness.fail_carry = True

    with pytest.raises(ExecutionFailure, match="controller aborted the lift"):
        harness._carry_and_release(["lift", "return"])

    # No detach, no hold stop and above all no open command: the object stays
    # gripped instead of being dropped in mid-air.
    assert harness.events == ["hold_start", "carry"]


def test_lift_and_return_never_run_a_grasp_check():
    """The carry trajectory must not be interruptible by grasp observations."""

    parameters = inspect.signature(ManualMinimalPick._execute_plans).parameters
    assert "monitor_grasp" not in parameters
    assert not hasattr(ManualMinimalPick, "_verify_gripper_hold_during_motion")
    assert not hasattr(ManualMinimalPick, "_gripper_hold_observation")


def test_planned_trajectory_seconds_reads_the_last_point():
    trajectory = RobotTrajectory()
    assert planned_trajectory_seconds(trajectory) == pytest.approx(0.0)

    point = JointTrajectoryPoint()
    point.time_from_start.sec = 12
    point.time_from_start.nanosec = 500_000_000
    trajectory.joint_trajectory.points = [JointTrajectoryPoint(), point]

    assert planned_trajectory_seconds(trajectory) == pytest.approx(12.5)


def test_execution_timeout_never_undercuts_the_planned_motion():
    """A 10 % velocity-scaled lift may outlast stage_timeout; let it finish."""

    assert execution_timeout(30.0, 40.0, 2.0) == pytest.approx(80.0)
    assert execution_timeout(30.0, 3.0, 2.0) == pytest.approx(30.0)


def test_execution_timeout_rejects_a_scale_below_one():
    with pytest.raises(ValueError, match="at least 1.0"):
        execution_timeout(30.0, 40.0, 0.5)


class ReachRecoveryHarness:
    """Exercise the back-off/re-approach loop without MoveIt or Nav2."""

    _acquire_grasp_plan = ManualMinimalPick._acquire_grasp_plan
    _base_clearance_options = ManualMinimalPick._base_clearance_options
    _base_reposition_allowed = ManualMinimalPick._base_reposition_allowed

    def __init__(self):
        self.parameters = {
            "grasp_reach_recovery_attempts": 2,
            "grasp_reach_backoff_distance": 0.15,
            "base_reposition_max_translation": 0.80,
            "base_reposition_table_clearance": 0.50,
            "base_reposition_min_table_clearance": 0.46,
            "base_reposition_retry_step": 0.02,
            "grasp_max_recovery_attempts": 3,
            "base_reposition_enabled": True,
        }
        self.base_motion_allowed = True
        self.alignment_needed = False
        self.repositions = []
        self.backoffs = []
        self.plans = 0
        self.plan_errors = []
        # Shadow the bound node methods so the test drives both decisions.
        self._base_reposition_allowed = lambda: self.base_motion_allowed
        self._alignment_needed = (
            lambda target, resolved, geometry, expanded: self.alignment_needed
        )

    def get_parameter(self, name):
        return SimpleNamespace(value=self.parameters[name])

    def get_logger(self):
        return SimpleNamespace(
            info=lambda *args, **kwargs: None,
            warning=lambda *args, **kwargs: None,
        )

    def _wait_for_named_target(self, catalog, resolved, geometry):
        del catalog, resolved, geometry
        return "target"

    def _maybe_reposition_base(
        self,
        target,
        catalog,
        resolved,
        geometry,
        expanded,
        folded,
        clearance_override=None,
    ):
        del catalog, resolved, geometry, expanded, folded
        self.repositions.append(clearance_override)
        if clearance_override is None:
            return "docked@preferred"
        return f"docked@{clearance_override:.3f}"

    def _plan_grasp_cycle(self, target, resolved, geometry, expanded, folded):
        del resolved, geometry, expanded, folded
        index = self.plans
        self.plans += 1
        if index < len(self.plan_errors) and self.plan_errors[index] is not None:
            raise self.plan_errors[index]
        return f"plan-for-{target}"

    def _back_off_and_detect(
        self, catalog, resolved, geometry, folded, distance
    ):
        del catalog, resolved, geometry, folded
        self.backoffs.append(distance)
        return "target-after-backoff"


def test_grasp_that_plans_in_place_never_moves_the_base():
    """A grasp that plans at the original pose must not dock first."""

    harness = ReachRecoveryHarness()

    detected, plan = harness._acquire_grasp_plan(
        None, None, None, None, None
    )

    assert harness.plans == 1
    assert harness.repositions == []
    assert harness.backoffs == []
    assert detected == "target"
    assert plan == "plan-for-target"


def test_any_failure_at_the_original_pose_earns_the_secondary_docking():
    harness = ReachRecoveryHarness()
    harness.plan_errors = [
        PlanningFailure("MoveIt rejected every analytically valid pitch")
    ]

    detected, plan = harness._acquire_grasp_plan(
        None, None, None, None, None
    )

    # Exactly one docking, using the configured preferred clearance.
    assert harness.repositions == [None]
    assert harness.backoffs == []
    assert detected == "docked@preferred"
    assert plan == "plan-for-docked@preferred"


def test_reach_failure_after_docking_backs_off_then_docks_closer():
    harness = ReachRecoveryHarness()
    harness.plan_errors = [
        ReachabilityFailure("target is outside horizontal arm reach"),
        ReachabilityFailure("still outside horizontal arm reach"),
    ]

    detected, plan = harness._acquire_grasp_plan(
        None, None, None, None, None
    )

    # Secondary docking, then back off and dock one clearance step closer.
    assert harness.repositions == [None, pytest.approx(0.48)]
    assert harness.backoffs == [pytest.approx(0.15)]
    assert detected == "docked@0.480"
    assert plan == "plan-for-docked@0.480"


def test_persistent_out_of_reach_reports_the_last_failure():
    harness = ReachRecoveryHarness()
    harness.plan_errors = [
        ReachabilityFailure("original pose"),
        ReachabilityFailure("after docking"),
        ReachabilityFailure("after first recovery"),
        ReachabilityFailure("after second recovery"),
    ]

    with pytest.raises(
        ReachabilityFailure, match="after second recovery"
    ):
        harness._acquire_grasp_plan(None, None, None, None, None)

    # 4 plans: original pose, secondary docking, and two recoveries.
    assert harness.plans == 4
    assert len(harness.backoffs) == 2
    assert harness.repositions == [None, pytest.approx(0.48), pytest.approx(0.46)]


def test_only_a_reach_failure_after_docking_triggers_a_third_docking():
    harness = ReachRecoveryHarness()
    harness.plan_errors = [
        ReachabilityFailure("target is outside horizontal arm reach"),
        PlanningFailure("MoveIt rejected every analytically valid pitch"),
    ]

    with pytest.raises(PlanningFailure, match="MoveIt rejected") as info:
        harness._acquire_grasp_plan(None, None, None, None, None)

    assert not isinstance(info.value, ReachabilityFailure)
    # The secondary docking happened, but no back-off was driven for a
    # collision failure.
    assert harness.repositions == [None]
    assert harness.backoffs == []


def test_backoff_distance_must_stay_below_the_reposition_limit():
    harness = ReachRecoveryHarness()
    harness.parameters["grasp_reach_backoff_distance"] = 0.90

    with pytest.raises(
        PlanningFailure, match="below base_reposition_max_translation"
    ):
        harness._acquire_grasp_plan(None, None, None, None, None)


def test_plan_only_run_never_drives_the_base_for_reach_recovery():
    """With docking disabled the reach failure is reported, not chased."""

    harness = ReachRecoveryHarness()
    harness.base_motion_allowed = False
    harness.plan_errors = [
        ReachabilityFailure("target is outside horizontal arm reach")
    ]

    with pytest.raises(ReachabilityFailure, match="outside horizontal arm reach"):
        harness._acquire_grasp_plan(None, None, None, None, None)

    assert harness.backoffs == []
    assert harness.plans == 1


def test_only_arm_reach_errors_are_classified_as_reachability_failures():
    reach = reach_or_planning_failure(
        ArmReachError("target is outside horizontal arm reach")
    )
    assert isinstance(reach, ReachabilityFailure)

    other = reach_or_planning_failure(
        GraspKinematicsError("maximum Cartesian step must be positive")
    )
    assert not isinstance(other, ReachabilityFailure)
    assert isinstance(other, PlanningFailure)


class AlignmentHarness:
    """Exercise the pre-plan alignment decision without TF or MoveIt."""

    _alignment_needed = ManualMinimalPick._alignment_needed

    def __init__(self):
        self.parameters = {
            "base_reposition_align_yaw_threshold": math.radians(20.0),
            "base_reposition_enabled": True,
        }
        self.base_motion_allowed = True
        self.yaw_change = 0.0
        self.approach_error = None
        self.messages = []
        self._base_reposition_allowed = lambda: self.base_motion_allowed

    def get_parameter(self, name):
        return SimpleNamespace(value=self.parameters[name])

    def get_logger(self):
        return SimpleNamespace(
            info=self.messages.append, warning=self.messages.append
        )

    def _object_aligned_approach(
        self, target, resolved, geometry, expanded, clearance_override=None
    ):
        del target, resolved, geometry, expanded, clearance_override
        if self.approach_error is not None:
            raise self.approach_error
        return "map", SimpleNamespace(), self.yaw_change


def test_small_off_axis_deviation_plans_in_place():
    harness = AlignmentHarness()
    harness.yaw_change = math.radians(10.0)

    assert harness._alignment_needed(None, None, None, None) is False
    assert any("未超过对齐阈值" in message for message in harness.messages)


def test_off_axis_deviation_at_the_threshold_still_plans_in_place():
    harness = AlignmentHarness()
    harness.yaw_change = math.radians(20.0)

    assert harness._alignment_needed(None, None, None, None) is False


def test_large_off_axis_deviation_aligns_before_planning():
    harness = AlignmentHarness()
    harness.yaw_change = math.radians(30.0)

    assert harness._alignment_needed(None, None, None, None) is True
    assert any("先做底盘二次定位对齐" in message for message in harness.messages)


def test_unreachable_docking_pose_does_not_block_in_place_planning():
    harness = AlignmentHarness()
    harness.approach_error = ReachabilityFailure(
        "no safe base approach is inside the arm workspace"
    )

    assert harness._alignment_needed(None, None, None, None) is False
    assert any("先在原地尝试抓取规划" in message for message in harness.messages)


def test_disabled_docking_never_aligns_before_planning():
    harness = AlignmentHarness()
    harness.base_motion_allowed = False
    harness.yaw_change = math.radians(80.0)

    assert harness._alignment_needed(None, None, None, None) is False


def test_off_axis_target_docks_before_the_first_plan():
    harness = ReachRecoveryHarness()
    harness.alignment_needed = True

    detected, plan = harness._acquire_grasp_plan(
        None, None, None, None, None
    )

    assert harness.plans == 1
    assert harness.repositions == [None]
    assert harness.backoffs == []
    assert plan == "plan-for-docked@preferred"


def test_off_axis_alignment_then_reach_failure_still_backs_off():
    """Alignment counts as the secondary docking, so only recovery is left."""

    harness = ReachRecoveryHarness()
    harness.alignment_needed = True
    harness.plan_errors = [
        ReachabilityFailure("still outside horizontal arm reach"),
        None,
    ]

    detected, plan = harness._acquire_grasp_plan(
        None, None, None, None, None
    )

    assert harness.backoffs == [pytest.approx(0.15)]
    assert harness.repositions == [None, pytest.approx(0.48)]
    assert detected == "docked@0.480"
    assert plan == "plan-for-docked@0.480"
