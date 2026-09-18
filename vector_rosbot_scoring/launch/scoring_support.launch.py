"""Start automatic answer support nodes for a scoring simulation run."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _launch_nodes(context):
    try:
        group_number = int(LaunchConfiguration("group_number").perform(context))
    except ValueError as error:
        raise RuntimeError("group_number must be a positive integer") from error
    if group_number <= 0:
        raise RuntimeError("group_number must be a positive integer")

    output_directory = Path(
        LaunchConfiguration("output_directory").perform(context)
    ).expanduser()
    if not output_directory.is_absolute() or not output_directory.is_dir():
        raise RuntimeError("output_directory must be an existing absolute directory")

    classes = list(
        dict.fromkeys(
            item.strip().lower().replace(" ", "_")
            for item in LaunchConfiguration("target_classes").perform(context).split(",")
            if item.strip()
        )
    )
    if not classes:
        raise RuntimeError("target_classes must be a comma-separated non-empty list")

    use_sim_time = (
        LaunchConfiguration("use_sim_time").perform(context).lower() == "true"
    )
    common = {"use_sim_time": use_sim_time}
    nodes = [
        Node(
            package="vector_rosbot_scoring",
            executable="corner_publisher",
            parameters=[
                common,
                {"corners_file": LaunchConfiguration("corners_file")},
            ],
            output="screen",
        ),
        Node(
            package="vector_rosbot_scoring",
            executable="answer_trigger",
            parameters=[
                common,
                {
                    "target_classes": classes,
                    "release_delay_seconds": float(
                        LaunchConfiguration("release_delay_seconds").perform(context)
                    ),
                },
            ],
            output="screen",
        ),
        Node(
            package="vector_rosbot_task_manager",
            executable="answer_writer",
            parameters=[
                common,
                {
                    "write_enabled": True,
                    "group_number": group_number,
                    "output_directory": str(output_directory),
                    "map_aligned_to_gazebo": False,
                    "status_topic": "/vector/competition/status",
                    "objects_topic": "/vector/perception/stable_objects",
                    "corners_topic": "/vector/perception/corner_observations",
                },
            ],
            output="screen",
        ),
    ]
    if LaunchConfiguration("ground_truth_odom").perform(context).lower() == "true":
        nodes.insert(
            0,
            Node(
                package="vector_rosbot_scoring",
                executable="gazebo_odom",
                parameters=[common],
                output="screen",
            ),
        )
    return nodes


def generate_launch_description() -> LaunchDescription:
    default_corners = PathJoinSubstitution(
        [
            FindPackageShare("vector_rosbot_scoring"),
            "config",
            "living_room_corners.yaml",
        ]
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("group_number", default_value="0"),
            DeclareLaunchArgument("target_classes", default_value="apple,coke_can"),
            DeclareLaunchArgument("output_directory", default_value=""),
            DeclareLaunchArgument("corners_file", default_value=default_corners),
            DeclareLaunchArgument("ground_truth_odom", default_value="true"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("release_delay_seconds", default_value="12.0"),
            OpaqueFunction(function=_launch_nodes),
        ]
    )
