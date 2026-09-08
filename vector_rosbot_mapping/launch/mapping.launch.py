from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    use_sim_time = LaunchConfiguration("use_sim_time")
    slam_parameters = PathJoinSubstitution(
        [FindPackageShare("vector_rosbot_mapping"), "config", "slam_toolbox.yaml"]
    )
    regions_file = PathJoinSubstitution(
        [FindPackageShare("vector_rosbot_mapping"), "config", "regions.yaml"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            Node(
                package="slam_toolbox",
                executable="async_slam_toolbox_node",
                name="slam_toolbox",
                parameters=[
                    slam_parameters,
                    {
                        "use_sim_time": ParameterValue(
                            use_sim_time, value_type=bool
                        )
                    },
                ],
                output="screen",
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
        ]
    )
