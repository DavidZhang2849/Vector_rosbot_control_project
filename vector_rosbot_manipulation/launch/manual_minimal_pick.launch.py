from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    parameters = PathJoinSubstitution([
        FindPackageShare("vector_rosbot_manipulation"),
        "config",
        "manipulation.yaml",
    ])
    object_name = LaunchConfiguration("object_name")
    execute = LaunchConfiguration("execute")

    return LaunchDescription([
        DeclareLaunchArgument("object_name"),
        DeclareLaunchArgument(
            "execute",
            default_value="false",
            choices=["true", "false"],
            description="False only plans; true commands the arm and gripper.",
        ),
        Node(
            package="vector_rosbot_manipulation",
            executable="manual_minimal_pick",
            name="manual_minimal_pick",
            output="screen",
            parameters=[
                parameters,
                {
                    "object_name": object_name,
                    "execute": ParameterValue(execute, value_type=bool),
                },
            ],
        ),
    ])
