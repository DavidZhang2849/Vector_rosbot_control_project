"""Start the vendor ROSbot XL simulation through one stable team entry point."""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def launch_setup(context):
    arguments = {
        "rviz": LaunchConfiguration("rviz"),
        "robot_model": "rosbot_xl",
        "configuration": "manipulation",
        "arm_activate": "True",
        "x": "-1.0",
        "y": "-2.0",
        "z": "0.0",
        "yaw": "0.0",
    }
    requested_world = LaunchConfiguration("gz_world").perform(context)
    # Omitting this argument lets the vendor launch choose its own example world.
    if requested_world != "default":
        arguments["gz_world"] = requested_world
    vendor_simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("rosbot_gazebo"), "launch", "simulation.launch.py"]
            )
        ),
        launch_arguments=arguments.items(),
    )
    return [vendor_simulation]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument(
                "gz_world",
                default_value="default",
                description=(
                    "Absolute path to the SDF world, or 'default' for the "
                    "vendor example world."
                ),
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
