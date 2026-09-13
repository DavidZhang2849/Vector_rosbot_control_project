"""Launch optional depth registration and the default-weight RGB-D YOLO debugger."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    package_share = FindPackageShare("vector_rosbot_perception")
    parameters = PathJoinSubstitution([package_share, "config", "yolo_tf_debug.yaml"])
    counter_parameters = PathJoinSubstitution(
        [package_share, "config", "perception.yaml"]
    )
    use_sim_time = LaunchConfiguration("use_sim_time")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "model_path",
                default_value=EnvironmentVariable("VECTOR_YOLO_MODEL", default_value=""),
                description="Absolute YOLO .pt path; alternatively set VECTOR_YOLO_MODEL.",
            ),
            DeclareLaunchArgument("target_frame", default_value="map"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("start_depth_registration", default_value="true"),
            DeclareLaunchArgument("start_counter", default_value="true"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([package_share, "launch", "depth_registration.launch.py"])
                ),
                launch_arguments={"use_sim_time": use_sim_time}.items(),
                condition=IfCondition(LaunchConfiguration("start_depth_registration")),
            ),
            OpaqueFunction(function=_make_yolo_node),
            Node(
                package="vector_rosbot_perception",
                executable="object_counter",
                parameters=[
                    counter_parameters,
                    {"use_sim_time": ParameterValue(use_sim_time, value_type=bool)},
                ],
                output="screen",
                condition=IfCondition(LaunchConfiguration("start_counter")),
            ),
        ]
    )


def _make_yolo_node(context):
    """Keep the YAML model path unless the caller supplied an explicit override."""
    package_share = FindPackageShare("vector_rosbot_perception")
    parameters = PathJoinSubstitution([package_share, "config", "yolo_tf_debug.yaml"])
    use_sim_time = LaunchConfiguration("use_sim_time")
    overrides = {
        "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
        "target_frame": LaunchConfiguration("target_frame"),
    }
    model_path = LaunchConfiguration("model_path").perform(context)
    if model_path:
        overrides["model_path"] = model_path
    return [
        Node(
            package="vector_rosbot_perception",
            executable="rgbd_yolo_node",
            name="rgbd_yolo_node",
            parameters=[parameters, overrides],
            output="screen",
        )
    ]
