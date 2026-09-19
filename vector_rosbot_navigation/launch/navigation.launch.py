"""ROSbot point-to-point navigation with AMCL, costmaps and RViz."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml


def validate_map(context):
    map_path = Path(LaunchConfiguration("map").perform(context))
    if not map_path.is_file():
        raise RuntimeError(
            f"Navigation map does not exist: {map_path}. "
            "Pass map:=/absolute/path/to/saved_map.yaml."
        )
    return []


def generate_launch_description() -> LaunchDescription:
    start_nav2 = LaunchConfiguration("start_nav2")
    start_waypoint_sequence = LaunchConfiguration("start_waypoint_sequence")
    use_sim_time = LaunchConfiguration("use_sim_time")
    map_file = LaunchConfiguration("map")
    navigation_share = FindPackageShare("vector_rosbot_navigation")
    nav2_params = RewrittenYaml(
        source_file=LaunchConfiguration("params_file"),
        root_key="",
        param_rewrites={
            "odom_topic": LaunchConfiguration("odom_topic"),
            "update_min_a": LaunchConfiguration("amcl_update_min_a"),
            "update_min_d": LaunchConfiguration("amcl_update_min_d"),
            "observation_sources": PythonExpression([
                "'scan scene' if '", LaunchConfiguration("use_sim_obstacles"),
                "'.lower() == 'true' else 'scan'",
            ]),
        },
        convert_types=True,
    )

    regions_file = PathJoinSubstitution(
        [FindPackageShare("vector_rosbot_mapping"), "config", "regions.yaml"]
    )
    client_parameters = PathJoinSubstitution(
        [FindPackageShare("vector_rosbot_navigation"), "config", "navigation.yaml"]
    )
    default_nav2_params = PathJoinSubstitution(
        [navigation_share, "config", "nav2_params.yaml"]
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
            # Scoped SetRemap rules below apply to standalone Humble nodes.
            "use_composition": "False",
            "use_namespace": "False",
            "namespace": "",
        }.items(),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("start_nav2", default_value="true"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument(
                "use_sim_obstacles", default_value=use_sim_time,
                description=(
                    "Require the live Gazebo CPU obstacle scan in both costmaps. "
                    "Defaults to use_sim_time; real robots use their /scan."
                ),
            ),
            DeclareLaunchArgument(
                "map",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("vector_rosbot_mapping"), "maps", "example_map.yaml"]
                ),
                description="Saved map YAML matching the current world.",
            ),
            DeclareLaunchArgument("params_file", default_value=default_nav2_params),
            DeclareLaunchArgument(
                "odom_topic",
                default_value="/odometry/wheels",
                description=(
                    "Odometry used by Nav2. The local simulation uses wheel odometry "
                    "because its vendor IMU output is invalid."
                ),
            ),
            DeclareLaunchArgument(
                "amcl_update_min_a",
                default_value="0.005",
                description="Minimum yaw change in radians before an AMCL scan update.",
            ),
            DeclareLaunchArgument(
                "amcl_update_min_d",
                default_value="0.005",
                description="Minimum translation in metres before an AMCL scan update.",
            ),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument(
                "rviz_config",
                default_value=PathJoinSubstitution(
                    [navigation_share, "rviz", "navigation.rviz"]
                ),
            ),
            DeclareLaunchArgument(
                "start_velocity_limiter",
                default_value="true",
                description="Set false when bringup already runs the velocity limiter.",
            ),
            DeclareLaunchArgument("start_named_client", default_value="true"),
            DeclareLaunchArgument(
                "start_waypoint_sequence",
                default_value="false",
                description=(
                    "Automatically navigate through every region listed in "
                    "regions.yaml (verified, navigate != false), waiting for the "
                    "configured recognition period after each "
                    "successful arrival before continuing."
                ),
            ),
            GroupAction(
                condition=IfCondition(start_nav2),
                actions=[
                    OpaqueFunction(function=validate_map),
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(
                            PathJoinSubstitution(
                                [
                                    FindPackageShare("vector_rosbot_base_control"),
                                    "launch",
                                    "base_control.launch.py",
                                ]
                            )
                        ),
                        launch_arguments={"use_sim_time": use_sim_time}.items(),
                        condition=IfCondition(LaunchConfiguration("start_velocity_limiter")),
                    ),
                    GroupAction(
                        actions=[
                            # Send controller AND recovery velocities through smoothing.
                            # Remap the smoother's output separately to avoid feedback.
                            SetRemap(src="cmd_vel", dst="/cmd_vel_nav"),
                            SetRemap(src="cmd_vel_smoothed", dst="/vector/cmd_vel_smoothed"),
                            nav2,
                        ]
                    ),
                    # Gate both DWB and recovery commands after smoothing.
                    # Humble recovery behaviors can otherwise keep moving on
                    # the last costmap even after an observation source dies.
                    Node(
                        package="vector_rosbot_navigation",
                        executable="scan_watchdog",
                        parameters=[nav2_params, {
                            "use_sim_time": use_sim_time,
                            "require_scene_scan": ParameterValue(
                                LaunchConfiguration("use_sim_obstacles"), value_type=bool
                            ),
                        }],
                        output="screen",
                    ),
                    Node(
                        package="rviz2",
                        executable="rviz2",
                        name="vector_navigation_rviz",
                        arguments=["-d", LaunchConfiguration("rviz_config")],
                        parameters=[
                            {"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}
                        ],
                        condition=IfCondition(LaunchConfiguration("rviz")),
                        output="screen",
                    ),
                ],
            ),
            Node(
                package="vector_rosbot_navigation",
                executable="named_navigation_client",
                condition=IfCondition(LaunchConfiguration("start_named_client")),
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
            Node(
                package="vector_rosbot_navigation",
                executable="sequential_waypoint_navigator",
                condition=IfCondition(start_waypoint_sequence),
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
