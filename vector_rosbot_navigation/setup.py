from glob import glob
from setuptools import find_packages, setup

package_name = "vector_rosbot_navigation"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    zip_safe=True,
    maintainer="Vector Team",
    maintainer_email="vector-team@example.com",
    description="ROSbot Nav2 navigation with AMCL, costmaps and RViz goals.",
    license="TODO",
    entry_points={
        "console_scripts": [
            "scan_watchdog = vector_rosbot_navigation.scan_watchdog:main",
            "named_navigation_client = "
            "vector_rosbot_navigation.named_navigation_client:main",
            "sequential_waypoint_navigator = "
            "vector_rosbot_navigation.sequential_waypoint_navigator:main",
        ],
    },
)
