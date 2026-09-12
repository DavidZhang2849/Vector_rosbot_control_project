from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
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
            DeclareLaunchArgument("start_image_observer", default_value="true"),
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
                condition=IfCondition(
                    PythonExpression(["'", LaunchConfiguration("use_yolo"), "' != 'true'"])
                ),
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
                parameters=[yolo_parameters, common],
                output="screen",
                condition=IfCondition(LaunchConfiguration("use_yolo")),
            ),
        ]
    )
