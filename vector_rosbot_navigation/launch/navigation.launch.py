from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    start_nav2 = LaunchConfiguration("start_nav2")
    use_sim_time = LaunchConfiguration("use_sim_time")
    map_file = LaunchConfiguration("map")
    nav2_params = LaunchConfiguration("params_file")

    regions_file = PathJoinSubstitution(
        [FindPackageShare("vector_rosbot_mapping"), "config", "regions.yaml"]
    )
    client_parameters = PathJoinSubstitution(
        [FindPackageShare("vector_rosbot_navigation"), "config", "navigation.yaml"]
    )
    default_nav2_params = PathJoinSubstitution(
        [FindPackageShare("nav2_bringup"), "params", "nav2_params.yaml"]
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("nav2_bringup"), "launch", "bringup_launch.py"]
            )
        ),
        launch_arguments={
            "map": map_file,
            "params_file": nav2_params,
            "slam": "False",
            "use_sim_time": use_sim_time,
            "autostart": "True",
        }.items(),
        condition=IfCondition(start_nav2),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("start_nav2", default_value="false"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument(
                "map",
                default_value="",
                description="Absolute path to the map YAML; required when start_nav2=true.",
            ),
            DeclareLaunchArgument("params_file", default_value=default_nav2_params),
            nav2,
            Node(
                package="vector_rosbot_navigation",
                executable="named_navigation_client",
                parameters=[
                    client_parameters,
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
