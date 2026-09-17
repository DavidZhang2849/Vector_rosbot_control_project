from pathlib import Path

import pytest
from shape_msgs.msg import SolidPrimitive

from vector_rosbot_manipulation.planning_scene import (
    MinimalPlanningScene,
    PlanningSceneConfigError,
)


CONFIG = (
    Path(__file__).parents[1]
    / "config"
    / "planning_scene"
    / "minimal_dining_table.yaml"
)


@pytest.fixture()
def scene():
    return MinimalPlanningScene(CONFIG)


def test_scene_contains_only_the_dining_table_surface(scene):
    assert tuple(scene.objects) == ("dining_table_surface",)
    assert scene.required_robot_links == ("body_link", "overhead_camera_mast_link")
    assert scene.collision_objects_for_region("kitchen") == ()


def test_table_surface_is_a_moveit_box_at_the_mapped_world_pose(scene):
    (table,) = scene.collision_objects_for_region("dining_table_approach")
    assert table.header.frame_id == "map"
    assert table.id == "dining_table_surface"
    assert table.primitives[0].type == SolidPrimitive.BOX
    assert table.primitives[0].dimensions == pytest.approx([0.5, 1.2, 0.03])
    assert table.primitive_poses[0].position.x == pytest.approx(3.7)
    assert table.primitive_poses[0].position.y == pytest.approx(4.0)
    assert table.primitive_poses[0].position.z == pytest.approx(0.765)


def test_required_self_collision_links_are_checked(scene):
    robot_description = """
    <robot name="test">
      <link name="body_link"><collision><geometry/></collision></link>
      <link name="overhead_camera_mast_link">
        <collision><geometry/></collision>
      </link>
    </robot>
    """
    scene.validate_robot_description(robot_description)

    with pytest.raises(PlanningSceneConfigError, match="overhead_camera_mast_link"):
        scene.validate_robot_description(
            '<robot name="test"><link name="body_link"><collision/></link></robot>'
        )


def test_room_geometry_or_octomap_cannot_be_enabled(tmp_path):
    text = CONFIG.read_text(encoding="utf-8")
    unsafe = tmp_path / "unsafe.yaml"
    unsafe.write_text(
        text.replace("import_all_world_geometry: false", "import_all_world_geometry: true"),
        encoding="utf-8",
    )
    with pytest.raises(PlanningSceneConfigError, match="room-wide"):
        MinimalPlanningScene(unsafe)
