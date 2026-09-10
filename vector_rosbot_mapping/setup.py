from glob import glob
from setuptools import find_packages, setup

package_name = "vector_rosbot_mapping"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/maps", glob("maps/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Vector Team",
    maintainer_email="vector-team@example.com",
    description="Offline mapping tools and named competition regions.",
    license="TODO",
    entry_points={
        "console_scripts": [
            "region_registry = vector_rosbot_mapping.region_registry:main",
            "map_lidar = vector_rosbot_mapping.map_lidar:main",
            "wheel_odometry_tf = "
            "vector_rosbot_mapping.wheel_odometry_tf:main",
        ],
    },
)
