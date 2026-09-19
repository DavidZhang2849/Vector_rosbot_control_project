"""Manual recovery command: fold the arm, then return to the last waypoint."""

import math
from pathlib import Path
from types import SimpleNamespace

from geometry_msgs.msg import Pose
import pytest
from builtin_interfaces.msg import Time
from shape_msgs.msg import SolidPrimitive
from moveit_msgs.msg import CollisionObject

from vector_rosbot_manipulation.grasp_kinematics import JointSolution
from vector_rosbot_manipulation.manual_minimal_pick import (
    ExecutionFailure,
    ManualMinimalPick,
    PlanningFailure,
)
from vector_rosbot_manipulation.manual_recovery import (
    DEFAULT_WAYPOINT,
    load_waypoint,
    split_application_and_ros_args,
    waypoint_goal,
)


REGIONS_FILE = (
    Path(__file__).parents[2]
    / "vector_rosbot_mapping"
    / "config"
    / "regions.yaml"
)


def test_configured_recovery_waypoint_matches_the_route_end():
    frame_id, position, orientation = load_waypoint(
        REGIONS_FILE, DEFAULT_WAYPOINT
    )

    assert frame_id == "map"
    assert position == pytest.approx([3.6993517875671387, 4.752820014953613, 0.0])
    assert orientation == pytest.approx(
        [0.0, 0.0, -0.7036411738200414, 0.7105554858736608]
    )


def test_unknown_recovery_waypoint_is_rejected(tmp_path):
    regions = tmp_path / "regions.yaml"
    regions.write_text(
        """frame_id: map
regions:
  dining_table_approach:
    position: [1.0, 2.0, 0.0]
    orientation: [0.0, 0.0, 0.0, 1.0]
    verified: true
""",
        encoding="utf-8",
    )

    with pytest.raises(ValueError, match="has no waypoint 'elsewhere'"):
        load_waypoint(regions, "elsewhere")


def test_unverified_recovery_waypoint_is_rejected(tmp_path):
    regions = tmp_path / "regions.yaml"
    regions.write_text(
        """frame_id: map
regions:
  dining_table_approach:
    position: [1.0, 2.0, 0.0]
    orientation: [0.0, 0.0, 0.0, 1.0]
    verified: false
""",
        encoding="utf-8",
    )

    with pytest.raises(ValueError, match="not enabled"):
        load_waypoint(regions, "dining_table_approach")


def test_malformed_recovery_waypoint_is_rejected(tmp_path):
    regions = tmp_path / "regions.yaml"
    regions.write_text(
        """frame_id: map
regions:
  dining_table_approach:
    position: [1.0, 2.0]
    orientation: [0.0, 0.0, 0.0, 1.0]
    verified: true
""",
        encoding="utf-8",
    )

    with pytest.raises(ValueError, match="malformed coordinates"):
        load_waypoint(regions, "dining_table_approach")


def test_recovery_goal_keeps_the_recorded_position_and_orientation():
    goal = waypoint_goal(
        "map", [1.5, -2.5, 0.0], [0.0, 0.0, -0.7036411738200414, 0.7105554858736608]
    )

    assert goal.pose.header.frame_id == "map"
    assert goal.pose.pose.position.x == pytest.approx(1.5)
    assert goal.pose.pose.position.y == pytest.approx(-2.5)
    assert goal.pose.pose.position.z == pytest.approx(0.0)
    # The full recorded quaternion, not a yaw-only rebuild.
    assert goal.pose.pose.orientation.z == pytest.approx(-0.7036411738200414)
    assert goal.pose.pose.orientation.w == pytest.approx(0.7105554858736608)


def test_recovery_cli_separates_application_and_ros_args():
    application, ros = split_application_and_ros_args(
        ["--hold", "--waypoint", "dining_table_approach", "--ros-args", "-p", "x:=1"]
    )

    assert application == ["--hold", "--waypoint", "dining_table_approach"]
    assert ros == ["--ros-args", "-p", "x:=1"]
    assert split_application_and_ros_args(["--hold"]) == (["--hold"], [])


class RecoveryHarness:
    """Exercise the recovery sequence without MoveIt or Nav2."""

    _recover_to_waypoint = ManualMinimalPick.recover_to_waypoint

    def __init__(self):
        self.execute_enabled = True
        self.events = []
        self.parameters = {"stage_timeout": 30.0}

    def get_parameter(self, name):
        return SimpleNamespace(value=self.parameters[name])

    def get_clock(self):
        return SimpleNamespace(
            now=lambda: SimpleNamespace(to_msg=Time)
        )

    def get_logger(self):
        return SimpleNamespace(
            info=lambda *args, **kwargs: None,
            warning=lambda *args, **kwargs: None,
        )

    def _wait_for_interfaces(self):
        self.events.append("interfaces")

    def _wait_for_stopped_base(self):
        self.events.append("stopped")

    def _wait_for_current_joints(self):
        self.events.append("joints")
        return (0.0, -1.0, 0.7, 0.3)

    def _wait_for_gripper_joint(self):
        self.events.append("gripper")

    def _fold_arm_for_recovery(self):
        self.events.append("fold")

    def _execute_navigation_goal(self, goal, context, timeout_parameter):
        self.events.append(("navigate", context, timeout_parameter))
        self.goal = goal


def test_recovery_folds_before_driving_and_waits_for_the_stop():
    harness = RecoveryHarness()

    harness._recover_to_waypoint(
        "map", [3.699, 4.753, 0.0], [0.0, 0.0, 0.0, 1.0], "dining_table_approach"
    )

    assert harness.events == [
        "interfaces",
        "stopped",
        "joints",
        "gripper",
        "fold",
        ("navigate", "recovery to dining_table_approach", "recovery_navigate_timeout"),
        "stopped",
    ]
    assert harness.goal.pose.header.frame_id == "map"
    assert harness.goal.pose.pose.position.x == pytest.approx(3.699)


def test_recovery_requires_execute_enabled():
    harness = RecoveryHarness()
    harness.execute_enabled = False

    with pytest.raises(PlanningFailure, match="needs execute:=true"):
        harness._recover_to_waypoint(
            "map", [0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]
        )

    assert harness.events == []


class FoldHarness:
    """Exercise the recovery fold without MoveIt."""

    _fold_arm_for_recovery = ManualMinimalPick._fold_arm_for_recovery

    def __init__(self):
        self.events = []
        self.attached = False
        self.folded_pose = JointSolution(0.0, -1.4660765716752369, 1.3962634015954636, 0.4886921905584123)
        self.current = JointSolution(*self.folded_pose.values)
        self.parameters = {"stage_timeout": 30.0}
        self._fold_completed = False
        self._arm_motion_started = False
        self._table = CollisionObject()
        self._table.id = "dining_table"
        shape = SolidPrimitive()
        shape.type = SolidPrimitive.BOX
        shape.dimensions = [1.0, 1.0, 0.03]
        pose = Pose()
        pose.orientation.w = 1.0
        self._table.primitives = [shape]
        self._table.primitive_poses = [pose]

    def get_parameter(self, name):
        return SimpleNamespace(value=self.parameters[name])

    def get_logger(self):
        return SimpleNamespace(
            info=lambda *args, **kwargs: None,
            warning=lambda *args, **kwargs: None,
        )

    def _attached_scene_objects(self):
        return self.attached

    def _configured_joint_pose(self, name):
        assert name == "folded_joint_positions"
        return self.folded_pose

    def _wait_for_current_joints(self):
        return self.current.values

    def _joint_pose_reached(self, current, target):
        return current.values == target.values

    def _table_collision(self):
        self.events.append("table_read")
        return self._table

    def _add_table(self):
        self.events.append("table_add")

    def _remove_table(self):
        self.events.append("table_remove")

    def _plan(self, label, target, start):
        self.events.append(("plan", label))
        return label

    def _execute_plans(self, plans):
        self.events.append(("execute", tuple(plans)))


def test_recovery_skips_folding_when_already_folded():
    harness = FoldHarness()

    harness._fold_arm_for_recovery()

    assert harness.events == []
    assert harness._fold_completed is True


def test_recovery_folds_a_moved_arm_under_the_table_constraint():
    harness = FoldHarness()
    harness.current = JointSolution(0.0, -1.0, 0.7, 0.3)

    harness._fold_arm_for_recovery()

    assert harness.events == [
        "table_read",
        "table_add",
        ("plan", "fold_recovery"),
        ("execute", ("fold_recovery",)),
        "table_remove",
    ]
    assert harness._fold_completed is True


def test_recovery_refuses_to_fold_a_held_object():
    harness = FoldHarness()
    harness.attached = True
    harness.current = JointSolution(0.0, -1.0, 0.7, 0.3)

    with pytest.raises(ExecutionFailure, match="仍附着物体"):
        harness._fold_arm_for_recovery()

    assert harness.events == []
    assert harness._fold_completed is False
