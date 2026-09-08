from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    parameters = PathJoinSubstitution(
        [
            FindPackageShare("vector_rosbot_task_manager"),
            "config",
            "task_manager.yaml",
        ]
    )
    return LaunchDescription(
        [
            Node(
                package="vector_rosbot_task_manager",
                executable="competition_manager",
                parameters=[parameters],
                output="screen",
            )
        ]
    )
