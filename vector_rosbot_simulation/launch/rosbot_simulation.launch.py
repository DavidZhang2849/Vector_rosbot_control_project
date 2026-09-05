"""Start the vendor ROSbot XL simulation through one stable team entry point."""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import ReplaceString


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

    arguments = {
        # Start the team-owned RViz instance below so that the scan display is
        # present by default.  The vendor configuration only shows the model.
        "rviz": "false",
        "robot_model": "rosbot_xl",
        "configuration": "manipulation",
        "arm_activate": "True",
        "gz_gui": LaunchConfiguration("gz_gui"),
        "gz_world": LaunchConfiguration("gz_world"),
    }
    vendor_simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("rosbot_gazebo"), "launch", "simulation.launch.py"]
            )
        ),
        launch_arguments=arguments.items(),
    )
    # Add RViz before passing ``rviz=false`` to the vendor include.  Evaluating
    # our choice above prevents that nested launch argument from disabling the
    # team-owned RViz instance through the shared launch context.
    actions.append(vendor_simulation)
    return actions


def generate_launch_description() -> LaunchDescription:
    vendor_gz_gui = PathJoinSubstitution(
        [FindPackageShare("husarion_gz_worlds"), "config", "teleop.config"]
    )
    gz_gui_with_lidar = ReplaceString(
        source_file=vendor_gz_gui,
        replacements={'<plugin filename="Teleop">': LIDAR_GUI_PLUGIN},
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "rviz",
                default_value="true",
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
                    [
                        FindPackageShare("husarion_gz_worlds"),
                        "worlds",
                        "husarion_world.sdf",
                    ]
                ),
                description="Absolute path to the SDF world.",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
