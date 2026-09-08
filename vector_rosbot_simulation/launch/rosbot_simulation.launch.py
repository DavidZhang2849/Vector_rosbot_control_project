"""Start the ROSbot XL simulation in the WPR example world.

This entry composes the pieces it needs directly instead of going through the
vendor ``simulation.launch.py``, whose argument forwarding is incomplete: the
vendor file only declares ``config_dir`` and ``rviz``, so passing
``robot_model`` / ``configuration`` / ``arm_activate`` / ``gz_world`` / spawn
pose through it silently drops them.  Composing here keeps the WPR world,
model/configuration, spawn pose and clock bridge all correct and machine-path
independent.
"""

from launch import LaunchDescription, LaunchService
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.actions import SetRemap
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import ReplaceString
from ament_index_python.packages import get_package_share_directory


LIDAR_GUI_PLUGIN = """
<plugin filename="VisualizeLidar" name="Visualize Lidar">
    <ignition-gui>
        <title>Laser scan</title>
        <property key="state" type="string">docked</property>
    </ignition-gui>
</plugin>
<plugin filename="Teleop">"""


def launch_setup(context):
    actions = []

    # ``competition.launch.py`` passes gz_world:="default" (or an empty value)
    # when it means "use the vendor example world" (i.e. the WPR example world
    # for this project).  Resolve that sentinel here so the WPR world is loaded
    # instead of a literal path named "default".
    gz_world = LaunchConfiguration("gz_world").perform(context).strip()
    if gz_world in ("", "default", "vendor"):
        gz_world = (
            get_package_share_directory("wpr_simulation_ros2") + "/worlds/example.world"
        )

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("husarion_gz_worlds"), "launch", "gz_sim.launch.py"]
            )
        ),
        launch_arguments={
            "gz_gui": LaunchConfiguration("gz_gui"),
            "gz_headless_mode": LaunchConfiguration("gz_headless_mode"),
            "gz_world": gz_world,
            "gz_log_level": LaunchConfiguration("gz_log_level"),
        }.items(),
    )

    # Bridge the Gazebo /clock topic so use_sim_time works.  This is what the
    # vendor simulation.launch.py normally does with its gz_bridge node.
    gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="gz_bridge",
        parameters=[
            {
                "config_file": PathJoinSubstitution(
                    [FindPackageShare("rosbot_gazebo"), "config", "gz_bridge.yaml"]
                )
            }
        ],
    )

    spawn_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("rosbot_gazebo"), "launch", "spawn_robot.launch.py"]
            )
        ),
        launch_arguments={
            "robot_model": LaunchConfiguration("robot_model"),
            "configuration": LaunchConfiguration("configuration"),
            "arm_activate": LaunchConfiguration("arm_activate"),
            "x": LaunchConfiguration("x"),
            "y": LaunchConfiguration("y"),
            "z": LaunchConfiguration("z"),
            "yaw": LaunchConfiguration("yaw"),
        }.items(),
    )

    actions.extend([gz_sim, gz_bridge, spawn_robot])

    # Synthetic lidar that raycasts the offline map from the robot's map pose.
    actions.append(
        Node(
            package="vector_rosbot_mapping",
            executable="map_lidar",
            parameters=[
                {
                    "map_file": LaunchConfiguration("map_file"),
                    "use_sim_time": True,
                }
            ],
            output="screen",
        )
    )

    if LaunchConfiguration("rviz").perform(context).lower() == "true":
        rviz_config = PathJoinSubstitution(
            [FindPackageShare("vector_rosbot_simulation"), "config", "lidar.rviz"]
        )
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="vector_simulation_rviz",
                arguments=["-d", rviz_config],
                parameters=[{"use_sim_time": True}],
                output="screen",
            )
        )
    return actions


def generate_launch_description() -> LaunchDescription:
    # Resolve the WPR package from AMENT_PREFIX_PATH so the path never depends on
    # the user name or the install location (source the WPR overlay first).
    wpr_share = FindPackageShare("wpr_simulation_ros2")

    vendor_gz_gui = PathJoinSubstitution(
        [FindPackageShare("husarion_gz_worlds"), "config", "teleop.config"]
    )
    gz_gui_with_lidar = ReplaceString(
        source_file=vendor_gz_gui,
        replacements={'<plugin filename="Teleop">': LIDAR_GUI_PLUGIN},
    )

    return LaunchDescription(
        [
            # Force the NVIDIA GPU so Gazebo can initialise a render engine for
            # its Sensors system (gpu_lidar / gpu_camera).  On Optimus laptops
            # without this, EGL falls back to Mesa and produces an empty
            # /scan, which keeps AMCL from localising.
            SetEnvironmentVariable(name="__GLX_VENDOR_LIBRARY_NAME", value="nvidia"),
            SetEnvironmentVariable(name="__NV_PRIME_RENDER_OFFLOAD", value="1"),
            SetEnvironmentVariable(name="DRI_PRIME", value="1"),
            SetEnvironmentVariable(
                name="__EGL_VENDOR_LIBRARY_FILENAMES",
                value="/usr/share/glvnd/egl_vendor.d/10_nvidia.json",
            ),
            # Resolve model:// resources in example.world while preserving the
            # resource paths supplied by the ROSbot workspace.
            AppendEnvironmentVariable(
                "IGN_GAZEBO_RESOURCE_PATH",
                value=PathJoinSubstitution([wpr_share, "models"]),
                prepend=True,
            ),
            AppendEnvironmentVariable(
                "GZ_SIM_RESOURCE_PATH",
                value=PathJoinSubstitution([wpr_share, "models"]),
                prepend=True,
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="False",
                choices=["true", "false", "True", "False"],
                description="Start RViz with the /scan laser visualization enabled.",
            ),
            DeclareLaunchArgument(
                "gz_gui",
                default_value=gz_gui_with_lidar,
                description=(
                    "Gazebo GUI configuration. The default adds the official "
                    "VisualizeLidar panel to the vendor teleoperation layout."
                ),
            ),
            DeclareLaunchArgument(
                "gz_world",
                default_value=PathJoinSubstitution(
                    [wpr_share, "worlds", "example.world"]
                ),
                description="Absolute path to the SDF world; defaults to the WPR example world.",
            ),
            DeclareLaunchArgument(
                "gz_log_level",
                default_value="1",
                choices=["0", "1", "2", "3", "4"],
                description="Gazebo console output level.",
            ),
            DeclareLaunchArgument(
                "gz_headless_mode",
                default_value="True",
                choices=["true", "false", "True", "False"],
                description=(
                    "Run Gazebo server-only (no GUI window).  The GUI crashes "
                    "on the RTX 50xx (drivers/EGL), which tears down the whole "
                    "launch; headless keeps the run stable.  RViz is used for "
                    "visualization instead."
                ),
            ),
            DeclareLaunchArgument(
                "map_file",
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare("vector_rosbot_mapping"),
                        "maps",
                        "wpr_fresh_map.yaml",
                    ]
                ),
                description="Saved map YAML used by the synthetic map lidar.",
            ),
            DeclareLaunchArgument("robot_model", default_value="rosbot_xl"),
            DeclareLaunchArgument("configuration", default_value="manipulation"),
            DeclareLaunchArgument("arm_activate", default_value="True"),
            DeclareLaunchArgument("x", default_value="0.0"),
            DeclareLaunchArgument("y", default_value="0.0"),
            DeclareLaunchArgument("z", default_value="0.10"),
            DeclareLaunchArgument("yaw", default_value="0.0"),
            OpaqueFunction(function=launch_setup),
        ]
    )


if __name__ == "__main__":
    launch_service = LaunchService()
    launch_service.include_launch_description(generate_launch_description())
    raise SystemExit(launch_service.run())
