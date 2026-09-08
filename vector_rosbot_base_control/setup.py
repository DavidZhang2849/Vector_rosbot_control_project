from glob import glob
from setuptools import find_packages, setup

package_name = "vector_rosbot_base_control"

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
    description="Safe upper-level velocity helpers for ROSbot.",
    license="TODO",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "safe_motion_demo = vector_rosbot_base_control.safe_motion_demo:main",
            "velocity_limiter = vector_rosbot_base_control.velocity_limiter:main",
        ],
    },
)
