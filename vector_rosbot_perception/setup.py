from glob import glob
from setuptools import find_packages, setup

package_name = "vector_rosbot_perception"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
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
    description="Perception, counting, and marker pipeline.",
    license="TODO",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "image_observer = vector_rosbot_perception.image_observer:main",
            "mock_detector = vector_rosbot_perception.mock_detector:main",
            "object_counter = vector_rosbot_perception.object_counter:main",
            "rgbd_yolo_node = vector_rosbot_perception.rgbd_yolo_node:main",
        ],
    },
)
