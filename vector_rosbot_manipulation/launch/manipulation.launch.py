from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    use_mock = LaunchConfiguration("use_mock")
    parameters = PathJoinSubstitution(
        [
            FindPackageShare("vector_rosbot_manipulation"),
            "config",
            "manipulation.yaml",
        ]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_mock", default_value="true"),
            Node(
                package="vector_rosbot_manipulation",
                executable="mock_pick_place_server",
                parameters=[
                    parameters,
                    {
                        "enabled": ParameterValue(
                            use_mock, value_type=bool
                        )
                    },
                ],
                output="screen",
                condition=IfCondition(use_mock),
            ),
            Node(
                package="vector_rosbot_manipulation",
                executable="joint_trajectory_demo",
                parameters=[parameters],
                output="screen",
            ),
        ]
    )
