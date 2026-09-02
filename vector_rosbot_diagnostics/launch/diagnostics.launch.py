from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    parameters = PathJoinSubstitution(
        [
            FindPackageShare("vector_rosbot_diagnostics"),
            "config",
            "diagnostics.yaml",
        ]
    )
    return LaunchDescription(
        [
            Node(
                package="vector_rosbot_diagnostics",
                executable="readiness_checker",
                parameters=[parameters],
                output="screen",
            )
        ]
    )
