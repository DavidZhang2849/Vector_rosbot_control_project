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
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Vector Team",
    maintainer_email="vector-team@example.com",
    description="Safe arm examples and mock pick-place action.",
    license="TODO",
    entry_points={
        "console_scripts": [
            "joint_trajectory_demo = "
            "vector_rosbot_manipulation.joint_trajectory_demo:main",
            "mock_pick_place_server = "
            "vector_rosbot_manipulation.mock_pick_place_server:main",
        ],
    },
)
