from glob import glob
from setuptools import find_packages, setup


package_name = "vector_rosbot_scoring"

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
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="Vector Team",
    maintainer_email="vector-team@example.com",
    description="Simulation-only scoring support and answer generation helpers.",
    license="TODO",
    entry_points={
        "console_scripts": [
            "answer_trigger = vector_rosbot_scoring.answer_trigger:main",
            "corner_publisher = vector_rosbot_scoring.corner_publisher:main",
            "gazebo_odom = vector_rosbot_scoring.gazebo_odom:main",
            "score_objects = vector_rosbot_scoring.score_objects:main",
            "validate_corners = vector_rosbot_scoring.validate_corners:main",
        ],
    },
)
