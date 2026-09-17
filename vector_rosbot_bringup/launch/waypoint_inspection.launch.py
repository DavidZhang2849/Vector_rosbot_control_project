"""Start Gazebo, RViz and continuous YOLO perception, then wait for the operator.

This launch deliberately does **not** start the waypoint navigator. Once Gazebo,
Nav2, RViz and the perception nodes are up, start the nine-waypoint inspection
by hand in another terminal:

    ros2 run vector_rosbot_navigation sequential_waypoint_navigator \
      --ros-args -p use_sim_time:=true

The RGB-D camera and the YOLO detector stay enabled for the whole session and
use the team weights under ``perception_data/wpr_yolo/weights/best.pt``; the
navigator no longer opens and closes the camera per waypoint.
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetLaunchConfiguration,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    EnvironmentVariable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.substitutions import FindPackageShare


def _include(package: str, launch_file: str, arguments, condition=None):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare(package), "launch", launch_file])
        ),
        launch_arguments=arguments.items(),
        condition=condition,
    )


def generate_launch_description() -> LaunchDescription:
    use_sim_time = LaunchConfiguration("use_sim_time")
    map_file = LaunchConfiguration("map")
    # IncludeLaunchDescription writes launch arguments into the shared launch
    # context and never restores them. The simulation include passes
    # rviz:=false, so reading ``rviz`` after it would always yield false and the
    # navigation window would silently disappear. Keep the caller's choice
    # under a private name that the simulation include cannot clobber.
    flow_rviz = LaunchConfiguration("flow_rviz")
    default_model_path = PathJoinSubstitution(
        [
            EnvironmentVariable("HOME"),
            "husarion_rosbot_ws",
            "perception_data",
            "wpr_yolo",
            "weights",
            "best.pt",
        ]
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("start_simulation", default_value="true"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument(
                "start_waypoint_sequence",
                default_value="false",
                description=(
                    "Keep this false to start the nine-waypoint navigator by "
                    "hand with 'ros2 run vector_rosbot_navigation "
                    "sequential_waypoint_navigator' once Nav2 is active."
                ),
            ),
            DeclareLaunchArgument(
                "map",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("vector_rosbot_mapping"), "maps", "example_map.yaml"]
                ),
            ),
            DeclareLaunchArgument(
                "model_path",
                default_value=EnvironmentVariable(
                    "VECTOR_YOLO_MODEL", default_value=default_model_path
                ),
                description=(
                    "Absolute YOLO .pt path. Defaults to the team weights at "
                    "~/husarion_rosbot_ws/perception_data/wpr_yolo/weights/best.pt; "
                    "VECTOR_YOLO_MODEL overrides the default."
                ),
            ),
            DeclareLaunchArgument(
                "gz_world",
                default_value="default",
                description="Absolute world path, or 'default' for the WPR example world.",
            ),
            # Capture the caller's RViz choice before the simulation include
            # overwrites the shared ``rviz`` launch configuration.
            SetLaunchConfiguration("flow_rviz", LaunchConfiguration("rviz")),
            _include(
                "vector_rosbot_simulation",
                "rosbot_simulation.launch.py",
                {
                    "gz_world": LaunchConfiguration("gz_world"),
                    "map_file": map_file,
                    "rviz": "false",
                },
                IfCondition(LaunchConfiguration("start_simulation")),
            ),
            _include(
                "vector_rosbot_perception",
                "perception.launch.py",
                {
                    "use_yolo": "true",
                    "use_mock": "false",
                    "use_sim_time": use_sim_time,
                    "model_path": LaunchConfiguration("model_path"),
                    "target_frame": "map",
                    "start_image_observer": "false",
                    "start_depth_registration": "true",
                    # Continuous recognition for the whole navigation.
                    "enabled_on_start": "true",
                },
            ),
            _include(
                "vector_rosbot_navigation",
                "navigation.launch.py",
                {
                    "use_sim_time": use_sim_time,
                    "map": map_file,
                    "rviz": flow_rviz,
                    "start_named_client": "false",
                    "start_waypoint_sequence": LaunchConfiguration(
                        "start_waypoint_sequence"
                    ),
                },
            ),
        ]
    )
