import math
from types import SimpleNamespace

from geometry_msgs.msg import Pose
from moveit_msgs.msg import AllowedCollisionEntry, AllowedCollisionMatrix
from moveit_msgs.msg import CollisionObject
import pytest
from shape_msgs.msg import SolidPrimitive
from vector_rosbot_interfaces.msg import DetectedObject, DetectedObjectArray

from vector_rosbot_manipulation.grasp_kinematics import (
    ArmGeometry,
    JointSolution,
    SimpleObjectGeometry,
)

from vector_rosbot_manipulation.manual_minimal_pick import (
    GripperMotionResult,
    ManualMinimalPick,
    PlanningFailure,
    TopMotionOption,
    contacting_target_fingers,
    gazebo_collision_matches_model,
    gripper_pressure_is_applied,
    gripper_position_is_stable,
    grasp_is_verified,
    model_gripper_contact_position,
    model_gripper_pressure_target,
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
        }

    def get_parameter(self, name):
        return SimpleNamespace(value=self.parameters[name])

    def get_logger(self):
        return SimpleNamespace(info=self.messages.append)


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
