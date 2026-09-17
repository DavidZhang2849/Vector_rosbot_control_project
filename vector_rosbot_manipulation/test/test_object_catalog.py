from dataclasses import replace
from pathlib import Path

import pytest
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from geometry_msgs.msg import PoseStamped
from shape_msgs.msg import Mesh, SolidPrimitive

from vector_rosbot_manipulation.object_catalog import (
    ObjectCatalog,
    ObjectCatalogError,
    grasp_mode,
)
from vector_rosbot_manipulation.grasp_kinematics import simple_object_geometry


CATALOG = Path(__file__).parents[1] / "config" / "grasp_objects" / "catalog.yaml"
EXPECTED_CLASSES = {
    "apple", "banana", "beer", "bleach_cleanser", "bowl", "chips_can",
    "coke_can", "cracker_box", "gelatin_box", "master_chef_can",
    "mustard_bottle", "pitcher_base", "potted_meat_can", "pudding_box",
    "sugar_box", "tomato_soup_can", "tuna_fish_can", "windex_bottle",
}


@pytest.fixture()
def catalog():
    try:
        wpr_share = get_package_share_directory("wpr_simulation_ros2")
    except PackageNotFoundError:
        pytest.skip("wpr_simulation_ros2 is not available in the sourced underlay")
    return ObjectCatalog(CATALOG, {"wpr_simulation_ros2": wpr_share})


def test_catalog_covers_all_detector_classes(catalog):
    assert set(catalog.names) == EXPECTED_CLASSES


def test_all_sdf_collisions_resolve_to_moveit_geometry(catalog):
    geometries = [
        geometry
        for name in catalog.names
        for geometry in catalog.resolve(name).geometries
    ]
    assert len(geometries) == 18
    assert sum(geometry.kind == "primitive" for geometry in geometries) == 11
    assert sum(geometry.kind == "mesh" for geometry in geometries) == 7


def test_all_catalog_objects_have_a_conservative_grasp_primitive(catalog):
    geometries = {
        name: simple_object_geometry(catalog.resolve(name))
        for name in catalog.names
    }

    assert all(geometry.height > 0.0 for geometry in geometries.values())
    assert all(geometry.grasp_width > 0.0 for geometry in geometries.values())
    assert geometries["apple"].primitive == "box"
    assert geometries["apple"].height == pytest.approx(0.07243, abs=1e-4)
    assert geometries["coke_can"].height == pytest.approx(0.1239, abs=1e-4)


def test_box_and_cylinder_use_moveit_dimension_order(catalog):
    cracker = catalog.resolve("cracker_box").geometries[0]
    assert cracker.primitive_type == "box"
    assert cracker.dimensions == pytest.approx((0.060, 0.158, 0.210))
    assert cracker.local_pose.position == pytest.approx((0.0, 0.0, 0.105))

    soup = catalog.resolve("tomato_soup_can").geometries[0]
    assert soup.primitive_type == "cylinder"
    assert soup.dimensions == pytest.approx((0.101, 0.033))


def test_link_and_collision_poses_are_preserved(catalog):
    beer = catalog.resolve("beer").geometries[0]
    assert beer.local_pose.position == pytest.approx((0.0, 0.0, 0.115))

    mustard = catalog.resolve("mustard_bottle").geometries[0]
    assert mustard.local_pose.position == pytest.approx((0.025, -0.005, 0.0))
    assert mustard.mesh_resource.endswith("/mustard_bottle/meshes/collision.dae")


def test_names_and_aliases_select_the_same_object(catalog):
    assert catalog.resolve("Coke Can").canonical_name == "coke_can"
    assert catalog.resolve("cola").canonical_name == "coke_can"
    with pytest.raises(ObjectCatalogError, match="Unknown grasp object"):
        catalog.resolve("not_an_object")


def test_profiles_select_side_or_top_grasp(catalog):
    modes = {name: grasp_mode(catalog.resolve(name)) for name in catalog.names}

    # Profiles whose mode is top, plus apple (round_top_or_side).
    assert modes["apple"] == "top"
    assert modes["tuna_fish_can"] == "top"
    assert modes["gelatin_box"] == "top"
    assert modes["pudding_box"] == "top"
    assert modes["potted_meat_can"] == "top"
    # Every side profile keeps the validated horizontal grasp.
    assert modes["coke_can"] == "side"
    assert modes["tomato_soup_can"] == "side"
    assert modes["cracker_box"] == "side"
    assert modes["sugar_box"] == "side"
    assert modes["windex_bottle"] == "side"
    assert modes["bowl"] == "side"
    # irregular_mesh and bowl_rim default to the side grasp.
    for name in ("banana", "bleach_cleanser", "mustard_bottle", "pitcher_base"):
        assert modes[name] == "side"
    assert set(modes.values()) <= {"side", "top"}


def test_object_entry_can_override_the_profile_mode(catalog):
    apple = catalog.resolve("apple")
    forced_side = replace(
        apple, grasp={**apple.grasp, "preferred_mode": "side"}
    )
    assert grasp_mode(forced_side) == "side"


def test_invalid_preferred_mode_is_rejected(catalog):
    apple = catalog.resolve("apple")
    broken = replace(
        apple, grasp={**apple.grasp, "preferred_mode": "diagonal"}
    )
    with pytest.raises(ObjectCatalogError, match="preferred_mode"):
        grasp_mode(broken)


def test_primitive_collision_object_is_ready_for_moveit(catalog):
    pose = PoseStamped()
    pose.header.frame_id = "base_link"
    pose.pose.orientation.w = 1.0
    collision = catalog.resolve("cracker_box").make_collision_object(
        pose, object_id="cracker_box_7"
    )
    assert collision.header.frame_id == "base_link"
    assert collision.id == "cracker_box_7"
    assert collision.type.key == "cracker_box"
    assert collision.primitives[0].type == SolidPrimitive.BOX
    assert collision.primitives[0].dimensions == pytest.approx([0.060, 0.158, 0.210])
    assert collision.primitive_poses[0].position.z == pytest.approx(0.105)


def test_mesh_collision_requires_explicit_loader(catalog):
    pose = PoseStamped()
    pose.pose.orientation.w = 1.0
    apple = catalog.resolve("apple")
    with pytest.raises(ObjectCatalogError, match="mesh_loader"):
        apple.make_collision_object(pose)

    calls = []

    def fake_mesh_loader(resource, scale):
        calls.append((resource, tuple(scale)))
        return Mesh()

    collision = apple.make_collision_object(pose, mesh_loader=fake_mesh_loader)
    assert len(collision.meshes) == 1
    assert calls == [(
        "package://wpr_simulation_ros2/models/apple/meshes/collision.dae",
        (1.0, 1.0, 1.0),
    )]
