"""Run the software contracts with deterministic mocks and no robot motion."""

from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    perception_share = FindPackageShare("vector_rosbot_perception")
    perception_parameters = PathJoinSubstitution(
        [perception_share, "config", "perception.yaml"]
    )
    mock_detections = PathJoinSubstitution(
        [perception_share, "config", "mock_detections.yaml"]
    )
    manipulation_parameters = PathJoinSubstitution(
        [
            FindPackageShare("vector_rosbot_manipulation"),
            "config",
            "manipulation.yaml",
        ]
    )
    base_parameters = PathJoinSubstitution(
        [
            FindPackageShare("vector_rosbot_base_control"),
            "config",
            "base_control.yaml",
        ]
    )

    return LaunchDescription(
        [
            Node(
                package="vector_rosbot_base_control",
                executable="velocity_limiter",
                parameters=[base_parameters, {"use_sim_time": False}],
                output="screen",
            ),
            Node(
                package="vector_rosbot_perception",
                executable="object_counter",
                parameters=[perception_parameters, {"use_sim_time": False}],
                output="screen",
            ),
            Node(
                package="vector_rosbot_perception",
                executable="mock_detector",
                parameters=[
                    perception_parameters,
                    {
                        "enabled": True,
                        "detections_file": mock_detections,
                        "publish_period": 1.0,
                        "use_sim_time": False,
                    },
                ],
                output="screen",
            ),
            Node(
                package="vector_rosbot_manipulation",
                executable="mock_pick_place_server",
                parameters=[
                    manipulation_parameters,
                    {"enabled": True, "use_sim_time": False},
                ],
                output="screen",
            ),
            Node(
                package="vector_rosbot_task_manager",
                executable="competition_manager",
                parameters=[
                    {
                        "dry_run": True,
                        "auto_start": True,
                        "run_manipulation_stage": True,
                        "target_classes": ["cola", "bowl", "windex_bottle"],
                        "mock_stage_duration": 1.0,
                        "deadline_seconds": 480.0,
                        "use_sim_time": False,
                    }
                ],
                output="screen",
            ),
            Node(
                package="vector_rosbot_diagnostics",
                executable="readiness_checker",
                parameters=[
                    {
                        "required_topics": [
                            "/vector/perception/counts",
                            "/vector/competition/status",
                        ],
                        "required_transforms": ["map->map"],
                        "check_period": 2.0,
                        "use_sim_time": False,
                    }
                ],
                output="screen",
            ),
        ]
    )
