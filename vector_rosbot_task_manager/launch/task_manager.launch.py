from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    write_answers = LaunchConfiguration("write_answers")
    group_number = LaunchConfiguration("group_number")
    output_directory = LaunchConfiguration("output_directory")
    map_aligned_to_gazebo = LaunchConfiguration("map_aligned_to_gazebo")
    parameters = PathJoinSubstitution(
        [
            FindPackageShare("vector_rosbot_task_manager"),
            "config",
            "task_manager.yaml",
        ]
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("write_answers", default_value="false"),
            DeclareLaunchArgument("group_number", default_value="0"),
            DeclareLaunchArgument("output_directory", default_value=""),
            DeclareLaunchArgument(
                "map_aligned_to_gazebo", default_value="false"
            ),
            Node(
                package="vector_rosbot_task_manager",
                executable="competition_manager",
                parameters=[parameters],
                output="screen",
            ),
            Node(
                package="vector_rosbot_task_manager",
                executable="answer_writer",
                parameters=[
                    parameters,
                    {
                        "write_enabled": ParameterValue(
                            write_answers, value_type=bool
                        ),
                        "group_number": ParameterValue(
                            group_number, value_type=int
                        ),
                        "output_directory": output_directory,
                        "map_aligned_to_gazebo": ParameterValue(
                            map_aligned_to_gazebo, value_type=bool
                        ),
                    },
                ],
                output="screen",
            ),
        ]
    )
