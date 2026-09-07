"""Start the vendor ROSbot XL simulation in the WPR example world."""

from launch import LaunchDescription, LaunchService
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import ReplaceString


# Resolved from `ros2 pkg prefix --share wpr_simulation_ros2` in run.sh.
# An explicit path also works without sourcing the WPR workspace overlay.
WPR_SIMULATION_SHARE = (
    "/home/steno/wpr_ros2_ws/install/wpr_simulation_ros2/share/wpr_simulation_ros2"
)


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
            # Resolve model:// resources in example.world while preserving
            # the resource paths supplied by the ROSbot workspace.
            AppendEnvironmentVariable(
                "IGN_GAZEBO_RESOURCE_PATH",
                value=WPR_SIMULATION_SHARE + "/models",
                prepend=True,
            ),
            AppendEnvironmentVariable(
                "GZ_SIM_RESOURCE_PATH",
                value=WPR_SIMULATION_SHARE + "/models",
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
                default_value=WPR_SIMULATION_SHARE + "/worlds/example.world",
                description="Absolute path to the SDF world; defaults to the WPR example world.",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )


if __name__ == "__main__":
    launch_service = LaunchService()
    launch_service.include_launch_description(generate_launch_description())
    raise SystemExit(launch_service.run())
