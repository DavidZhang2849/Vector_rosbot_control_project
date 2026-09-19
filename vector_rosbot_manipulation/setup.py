from glob import glob
from setuptools import find_packages, setup

package_name = "vector_rosbot_manipulation"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        (
            "share/" + package_name + "/config/grasp_objects",
            glob("config/grasp_objects/*.yaml"),
        ),
        (
            "share/" + package_name + "/config/planning_scene",
            glob("config/planning_scene/*.yaml"),
        ),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Vector Team",
    maintainer_email="vector-team@example.com",
    description="MoveIt planning-scene and guarded grasp tools for ROSbot.",
    license="TODO",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "joint_trajectory_demo = "
            "vector_rosbot_manipulation.joint_trajectory_demo:main",
            "mock_pick_place_server = "
            "vector_rosbot_manipulation.mock_pick_place_server:main",
            "manual_minimal_pick = "
            "vector_rosbot_manipulation.manual_minimal_pick:main",
            "pick_object = vector_rosbot_manipulation.pick_object:main",
            "recover_to_dining_table = "
            "vector_rosbot_manipulation.manual_recovery:main",
            "inspect_grasp_object = "
            "vector_rosbot_manipulation.object_catalog:main",
            "inspect_planning_scene = "
            "vector_rosbot_manipulation.planning_scene:main",
        ],
    },
)
