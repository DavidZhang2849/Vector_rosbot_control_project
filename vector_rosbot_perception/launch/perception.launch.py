from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    use_mock = LaunchConfiguration("use_mock")
    use_sim_time = LaunchConfiguration("use_sim_time")
    package_share = FindPackageShare("vector_rosbot_perception")
    parameters = PathJoinSubstitution([package_share, "config", "perception.yaml"])
    yolo_parameters = PathJoinSubstitution(
        [package_share, "config", "yolo_tf_debug.yaml"]
    )
    mock_file = PathJoinSubstitution(
        [package_share, "config", "mock_detections.yaml"]
    )
    common = {
        "use_sim_time": ParameterValue(use_sim_time, value_type=bool)
    }
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_mock", default_value="false"),
            DeclareLaunchArgument("use_yolo", default_value="false"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("start_image_observer", default_value="false"),
            DeclareLaunchArgument(
                "model_path",
                default_value=EnvironmentVariable("VECTOR_YOLO_MODEL", default_value=""),
                description="Absolute YOLO .pt path; alternatively set VECTOR_YOLO_MODEL.",
            ),
            DeclareLaunchArgument("target_frame", default_value="map"),
            DeclareLaunchArgument("start_depth_registration", default_value="true"),
            DeclareLaunchArgument(
                "enabled_on_start",
                default_value="false",
                description=(
                    "Open the RGB-D subscriptions immediately instead of waiting "
                    "for the /vector/perception/set_enabled gate. Set true for "
                    "continuous recognition during the whole navigation."
                ),
            ),
            OpaqueFunction(
                function=_validate_yolo_model,
                condition=IfCondition(LaunchConfiguration("use_yolo")),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [package_share, "launch", "depth_registration.launch.py"]
                    )
                ),
                launch_arguments={"use_sim_time": use_sim_time}.items(),
                condition=IfCondition(
                    PythonExpression(
                        [
                            "'", LaunchConfiguration("use_yolo"), "' == 'true' and '",
                            LaunchConfiguration("start_depth_registration"), "' == 'true'",
                        ]
                    )
                ),
            ),
            Node(
                package="vector_rosbot_perception",
                executable="image_observer",
                parameters=[parameters, common],
                output="screen",
                condition=IfCondition(LaunchConfiguration("start_image_observer")),
            ),
            Node(
                package="vector_rosbot_perception",
                executable="object_counter",
                parameters=[parameters, common],
                output="screen",
            ),
            Node(
                package="vector_rosbot_perception",
                executable="mock_detector",
                parameters=[
                    parameters,
                    common,
                    {"enabled": True, "detections_file": mock_file},
                ],
                output="screen",
                condition=IfCondition(
                    PythonExpression(
                        ["'", use_mock, "' == 'true' and '", LaunchConfiguration("use_yolo"), "' != 'true'"]
                    )
                ),
            ),
            Node(
                package="vector_rosbot_perception",
                executable="rgbd_yolo_node",
                parameters=[
                    yolo_parameters,
                    common,
                    {
                        "model_path": LaunchConfiguration("model_path"),
                        "target_frame": LaunchConfiguration("target_frame"),
                        "enabled_on_start": ParameterValue(
                            LaunchConfiguration("enabled_on_start"), value_type=bool
                        ),
                    },
                ],
                output="screen",
                condition=IfCondition(LaunchConfiguration("use_yolo")),
            ),
        ]
    )


def _validate_yolo_model(context):
    model_path = Path(LaunchConfiguration("model_path").perform(context)).expanduser()
    if not model_path.is_file():
        raise RuntimeError(
            f"YOLO model does not exist: {model_path}. Pass model_path:=/absolute/model.pt "
            "or set VECTOR_YOLO_MODEL."
        )
    return []
