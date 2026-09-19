import math
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET

import pytest
from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_share_directory,
)

from vector_rosbot_manipulation.grasp_kinematics import (
    TOP_TOOL_PITCH,
    ArmGeometry,
    ArmReachError,
    GraspKinematicsError,
    linear_positions,
    object_center_from_front_surface,
    simple_object_geometry,
)
from vector_rosbot_manipulation.object_catalog import CollisionGeometry, LocalPose


def _rotation(rpy):
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def _generated_manipulation_urdf() -> str:
    """Return the URDF the MoveIt configuration and the sim actually use."""

    xacro = shutil.which("xacro")
    if xacro is None:
        pytest.skip("xacro is not available")
    try:
        description = Path(get_package_share_directory("rosbot_description"))
    except PackageNotFoundError:
        pytest.skip("rosbot_description is not available in the sourced underlay")
    source = description / "urdf" / "rosbot_xl.urdf.xacro"
    if not source.is_file():
        pytest.skip(f"{source} does not exist")
    completed = subprocess.run(
        [
            xacro,
            str(source),
            f"components_config:={description / 'config' / 'rosbot_xl' / 'manipulation.yaml'}",
            "configuration:=manipulation",
            "use_sim:=true",
        ],
        capture_output=True,
        text=True,
        check=True,
    )
    return completed.stdout


def _joint_origin(urdf: str, joint_name: str) -> tuple[float, float, float]:
    root = ET.fromstring(urdf)
    for joint in root.findall("joint"):
        if joint.get("name") != joint_name:
            continue
        origin = joint.find("origin")
        return tuple(
            float(value) for value in (origin.get("xyz") or "0 0 0").split()
        )
    raise AssertionError(f"{joint_name} is missing from the generated URDF")


def _zero_pose_position(urdf: str, target_link: str) -> tuple[float, float, float]:
    """Translation from the URDF root to ``target_link`` with all joints at 0."""

    root = ET.fromstring(urdf)
    parents = {}
    for joint in root.findall("joint"):
        origin = joint.find("origin")
        parents[joint.find("child").get("link")] = (
            joint.find("parent").get("link"),
            [float(v) for v in (origin.get("xyz") or "0 0 0").split()],
            [float(v) for v in (origin.get("rpy") or "0 0 0").split()],
        )
    chain = []
    link = target_link
    while link in parents:
        parent, xyz, rpy = parents[link]
        chain.append((xyz, rpy))
        link = parent
    chain.reverse()

    rotation = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    position = [0.0, 0.0, 0.0]
    for xyz, rpy in chain:
        rotated = [
            sum(rotation[row][column] * xyz[column] for column in range(3))
            for row in range(3)
        ]
        position = [position[i] + rotated[i] for i in range(3)]
        current = _rotation(rpy)
        rotation = [
            [
                sum(rotation[row][k] * current[k][column] for k in range(3))
                for column in range(3)
            ]
            for row in range(3)
        ]
    return tuple(position)


class ResolvedStub:
    def __init__(self, geometry):
        self.geometries = (geometry,)


def primitive(kind, dimensions, center_z=0.0):
    return CollisionGeometry(
        "primitive",
        kind,
        dimensions,
        None,
        (1.0, 1.0, 1.0),
        LocalPose((0.0, 0.0, center_z), (0.0, 0.0, 0.0, 1.0)),
    )


def test_horizontal_inverse_matches_forward_kinematics():
    arm = ArmGeometry()
    expected = (0.34, 0.05, 0.82)
    solution = arm.solve_horizontal(expected)
    assert arm.forward(solution) == pytest.approx(expected, abs=1e-8)
    assert solution.tool_pitch == pytest.approx(0.0, abs=1e-10)


def test_unreachable_horizontal_pose_is_rejected():
    with pytest.raises(GraspKinematicsError, match="outside horizontal arm reach"):
        ArmGeometry().solve_horizontal((1.5, 0.0, 0.8))


def test_unreachable_horizontal_pose_is_flagged_as_a_reach_error():
    """Only reach shortfalls may drive the base re-approach recovery."""

    with pytest.raises(ArmReachError, match="outside horizontal arm reach"):
        ArmGeometry().solve_horizontal((1.5, 0.0, 0.8))


def test_highest_pose_keeps_joint_margin_and_horizontal_tool():
    arm = ArmGeometry()
    start = (0.34, 0.05, 0.80)
    lift_z, solution = arm.highest_horizontal_pose(
        start, ceiling_z=1.1, sample_step=0.01, limit_margin_z=0.01
    )
    assert lift_z > start[2] + 0.05
    assert lift_z <= 1.09 + 1e-9
    assert solution.tool_pitch == pytest.approx(0.0)
    assert arm.forward(solution)[2] == pytest.approx(lift_z)


def test_top_inverse_points_the_tool_straight_down():
    arm = ArmGeometry()
    expected = (0.09, 0.0, 0.72)
    solution = arm.solve_top(expected)
    assert arm.forward(solution) == pytest.approx(expected, abs=1e-8)
    assert solution.tool_pitch == pytest.approx(TOP_TOOL_PITCH, abs=1e-10)


def test_top_pose_beyond_vertical_workspace_is_rejected():
    with pytest.raises(GraspKinematicsError, match="outside vertical arm reach"):
        ArmGeometry().solve_top((0.80, 0.0, 0.80))


def test_vertical_tool_reach_stops_short_of_the_far_tabletop():
    """A vertical tool reaches the tabletop only out to a limited radius.

    With the lengthened link3/link4 a vertical tool is usable again near the
    robot, but past x ~ 0.49 m (r = 0.60 m) it can no longer reach the 0.78 m
    tabletop, which is why the top grasp keeps the 40..60 deg side-above
    approach instead of a vertical one.
    """

    arm = ArmGeometry()
    assert arm.solve_top((0.30, 0.0, 0.78)) is not None
    for x in (0.50, 0.55, 0.60):
        with pytest.raises(GraspKinematicsError):
            arm.solve_top((x, 0.0, 0.78))


def test_shallow_tool_pitch_reaches_the_tabletop():
    arm = ArmGeometry()
    solution = arm.solve_tool_pitch((0.14, 0.0, 0.805), math.radians(60.0))
    assert arm.forward(solution) == pytest.approx((0.14, 0.0, 0.805), abs=1e-8)
    assert solution.tool_pitch == pytest.approx(math.radians(60.0))


def test_highest_top_pose_keeps_vertical_tool_and_margin():
    arm = ArmGeometry()
    start = (0.09, 0.0, 0.66)
    lift_z, solution = arm.highest_top_pose(
        start, ceiling_z=1.1, sample_step=0.01, limit_margin_z=0.01
    )
    assert lift_z > start[2] + 0.05
    assert lift_z <= 1.09 + 1e-9
    assert solution.tool_pitch == pytest.approx(TOP_TOOL_PITCH)
    assert arm.forward(solution)[2] == pytest.approx(lift_z)


def test_tool_pitch_pose_matches_forward_kinematics_for_a_tilt():
    arm = ArmGeometry()
    expected = (0.14, 0.03, 0.805)
    solution = arm.solve_tool_pitch(expected, math.radians(60.0))
    assert arm.forward(solution) == pytest.approx(expected, abs=1e-8)
    assert solution.tool_pitch == pytest.approx(math.radians(60.0))


def test_simple_shapes_provide_height_and_grasp_width():
    box = simple_object_geometry(ResolvedStub(primitive("box", (0.06, 0.15, 0.21))))
    assert box.height == pytest.approx(0.21)
    assert box.grasp_width == pytest.approx(0.06)
    assert box.approach_depth == pytest.approx(0.15)
    assert box.center_offset_z == pytest.approx(0.0)

    cylinder = simple_object_geometry(
        ResolvedStub(primitive("cylinder", (0.10, 0.033), center_z=0.05))
    )
    assert cylinder.height == pytest.approx(0.10)
    assert cylinder.grasp_width == pytest.approx(0.066)
    assert cylinder.approach_depth == pytest.approx(0.066)
    assert cylinder.center_offset_z == pytest.approx(0.05)


def test_front_surface_is_shifted_away_from_robot_to_object_center():
    center = object_center_from_front_surface(
        surface_position=(0.30, 0.0, 0.84),
        arm_mount_xy=(-0.10, 0.0),
        approach_depth=0.06,
        center_z=0.83,
    )

    assert center == pytest.approx((0.33, 0.0, 0.83))


def test_cartesian_segments_honor_maximum_step_and_end_exactly():
    points = linear_positions((0.0, 0.0, 0.0), (0.0, 0.0, 0.055), 0.02)
    assert len(points) == 3
    assert points[-1] == pytest.approx((0.0, 0.0, 0.055))
    assert all(
        math.dist(left, right) <= 0.02
        for left, right in zip(((0.0, 0.0, 0.0), *points), points)
    )


def test_analytic_arm_geometry_matches_the_manipulation_urdf():
    """The analytic IK must follow body.xacro, or grasps aim at empty space.

    Whenever the arm model is replaced (longer link3/link4, a taller joint1
    spacer, a different gripper) this test fails until ArmGeometry and the
    manual_minimal_pick arm_* parameters are updated with it.
    """

    urdf = _generated_manipulation_urdf()
    arm = ArmGeometry()

    shoulder = _zero_pose_position(urdf, "link3")
    assert shoulder[0] == pytest.approx(arm.mount_x, abs=1e-6)
    assert shoulder[1] == pytest.approx(arm.mount_y, abs=1e-6)
    assert shoulder[2] == pytest.approx(arm.shoulder_z, abs=1e-6)

    joint3 = _joint_origin(urdf, "joint3")
    assert joint3[0] == pytest.approx(arm.upper_x, abs=1e-6)
    assert joint3[1] == pytest.approx(0.0, abs=1e-6)
    assert joint3[2] == pytest.approx(arm.upper_z, abs=1e-6)

    assert _joint_origin(urdf, "joint4")[0] == pytest.approx(
        arm.forearm_length, abs=1e-6
    )
    assert _joint_origin(urdf, "end_effector_joint")[0] == pytest.approx(
        arm.tool_length, abs=1e-6
    )


def test_joint1_spacer_keeps_the_arm_on_the_raised_platform():
    """The joint1 cylinder stays tripled (0.12 -> 0.36 m), +0.24 m of lift."""

    urdf = _generated_manipulation_urdf()
    spacer_lift = _joint_origin(urdf, "joint1")[2] - 0.034
    assert spacer_lift == pytest.approx(0.24, abs=1e-6)
    # shoulder_z = wheel radius + cover + (spacer + joint2 offset)
    assert _zero_pose_position(urdf, "link3")[2] == pytest.approx(0.6559, abs=1e-3)


def test_sim_gripper_has_physical_contact_sensors():
    root = ET.fromstring(_generated_manipulation_urdf())
    expected = {
        "gripper_left_link": (
            "gripper_left_link_collision",
            "/vector/gripper/left_contacts",
        ),
        "gripper_right_link": (
            "gripper_right_link_collision",
            "/vector/gripper/right_contacts",
        ),
    }

    for reference, (collision, topic) in expected.items():
        gazebo = next(
            element
            for element in root.findall("gazebo")
            if element.get("reference") == reference
        )
        sensor = gazebo.find("sensor")
        assert sensor is not None
        assert sensor.get("type") == "contact"
        assert sensor.findtext("contact/collision") == collision
        assert sensor.findtext("contact/topic") == topic


def test_sim_right_gripper_joint_is_registered_as_mimic():
    root = ET.fromstring(_generated_manipulation_urdf())
    right_joint = next(
        joint
        for ros2_control in root.findall("ros2_control")
        for joint in ros2_control.findall("joint")
        if joint.get("name") == "gripper_right_joint"
    )
    parameters = {
        parameter.get("name"): parameter.text
        for parameter in right_joint.findall("param")
    }

    assert parameters == {
        "mimic": "gripper_left_joint",
        "multiplier": "1",
    }
    assert right_joint.find("command_interface") is None
