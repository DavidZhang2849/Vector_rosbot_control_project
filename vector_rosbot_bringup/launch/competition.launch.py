"""Compose the initial competition system with explicit safe feature switches."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def include(package: str, launch_file: str, arguments=None, condition=None):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare(package), "launch", launch_file]
            )
        ),
        launch_arguments=(arguments or {}).items(),
        condition=condition,
    )


def generate_launch_description() -> LaunchDescription:
    start_simulation = LaunchConfiguration("start_simulation")
    start_nav2 = LaunchConfiguration("start_nav2")
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_mock_perception = LaunchConfiguration("use_mock_perception")
    use_mock_manipulation = LaunchConfiguration("use_mock_manipulation")
    dry_run = LaunchConfiguration("dry_run")
    run_manipulation = LaunchConfiguration("run_manipulation_stage")
    write_answers = LaunchConfiguration("write_answers")
    group_number = LaunchConfiguration("group_number")
    output_directory = LaunchConfiguration("output_directory")
    map_aligned_to_gazebo = LaunchConfiguration("map_aligned_to_gazebo")
    map_file = LaunchConfiguration("map")
    gz_world = LaunchConfiguration("gz_world")
    rviz = LaunchConfiguration("rviz")

    task_parameters = PathJoinSubstitution(
        [
            FindPackageShare("vector_rosbot_task_manager"),
            "config",
            "task_manager.yaml",
        ]
    )
    diagnostics_parameters = PathJoinSubstitution(
        [
            FindPackageShare("vector_rosbot_diagnostics"),
            "config",
            "diagnostics.yaml",
        ]
    )
    regions_file = PathJoinSubstitution(
        [FindPackageShare("vector_rosbot_mapping"), "config", "regions.yaml"]
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("start_simulation", default_value="true"),
            DeclareLaunchArgument("start_nav2", default_value="true"),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("use_mock_perception", default_value="false"),
            DeclareLaunchArgument("use_mock_manipulation", default_value="true"),
            DeclareLaunchArgument("dry_run", default_value="true"),
            DeclareLaunchArgument("write_answers", default_value="false"),
            DeclareLaunchArgument("group_number", default_value="0"),
            DeclareLaunchArgument("output_directory", default_value=""),
            DeclareLaunchArgument(
                "map_aligned_to_gazebo", default_value="false"
            ),
            DeclareLaunchArgument(
                "run_manipulation_stage", default_value="false"
            ),
            DeclareLaunchArgument(
                "map",
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare("vector_rosbot_mapping"),
                        "maps",
                        "example_map.yaml",
                    ]
                ),
                description="Saved map YAML matching the current world.",
            ),
            DeclareLaunchArgument(
                "gz_world",
                default_value="default",
                description="Absolute world path, or 'default' for vendor world.",
            ),
            include(
                "vector_rosbot_simulation",
                "rosbot_simulation.launch.py",
                {"gz_world": gz_world, "map_file": map_file},
                IfCondition(start_simulation),
            ),
            include(
                "vector_rosbot_base_control",
                "base_control.launch.py",
                {"use_sim_time": use_sim_time},
            ),
            include(
                "vector_rosbot_navigation",
                "navigation.launch.py",
                {
                    "start_nav2": start_nav2,
                    "use_sim_time": use_sim_time,
                    "map": map_file,
                    "start_velocity_limiter": "false",
                    "rviz": rviz,
                },
            ),
            Node(
                package="vector_rosbot_mapping",
                executable="region_registry",
                parameters=[
                    {"regions_file": regions_file},
                    {
                        "use_sim_time": ParameterValue(
                            use_sim_time, value_type=bool
                        )
                    },
                ],
                output="screen",
            ),
            include(
                "vector_rosbot_perception",
                "perception.launch.py",
                {
                    "use_mock": use_mock_perception,
                    "use_sim_time": use_sim_time,
                },
            ),
            include(
                "vector_rosbot_manipulation",
                "manipulation.launch.py",
                {"use_mock": use_mock_manipulation},
            ),
            Node(
                package="vector_rosbot_task_manager",
                executable="competition_manager",
                parameters=[
                    task_parameters,
                    {
                        "dry_run": ParameterValue(dry_run, value_type=bool),
                        "run_manipulation_stage": ParameterValue(
                            run_manipulation, value_type=bool
                        ),
                        "use_sim_time": ParameterValue(
                            use_sim_time, value_type=bool
                        ),
                    },
                ],
                output="screen",
            ),
            Node(
                package="vector_rosbot_task_manager",
                executable="answer_writer",
                parameters=[
                    task_parameters,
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
                        "use_sim_time": ParameterValue(
                            use_sim_time, value_type=bool
                        ),
                    },
                ],
                output="screen",
            ),
            Node(
                package="vector_rosbot_diagnostics",
                executable="readiness_checker",
                parameters=[
                    diagnostics_parameters,
                    {
                        "use_sim_time": ParameterValue(
                            use_sim_time, value_type=bool
                        )
                    },
                ],
                output="screen",
            ),
        ]
    )
