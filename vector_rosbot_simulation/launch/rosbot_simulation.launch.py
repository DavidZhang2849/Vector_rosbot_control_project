"""Start the vendor ROSbot XL simulation through one stable team entry point."""

import os
import uuid
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import ReplaceString

# This package is installed in a separate workspace which is intentionally not
# sourced when the ROSbot simulation is launched.  Keep the absolute share path
# used by the original launch file so that the WPR world and models can still be
# resolved on this machine.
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

    # 1. 注入所有依赖包的模型与地图环境变量，确保机器人/机械臂 Mesh 都能被找得到
    try:
        wpr_pkg_dir = WPR_SIMULATION_SHARE
        wpr_models_dir = os.path.join(wpr_pkg_dir, "models")
        wpr_worlds_dir = os.path.join(wpr_pkg_dir, "worlds")

        # 增加机械臂和车身 description 包的路径注入
        rosbot_desc_dir = get_package_share_directory("rosbot_description")
        arm_desc_dir = get_package_share_directory("open_manipulator_x_description")

        resource_paths = [
            wpr_pkg_dir,
            wpr_models_dir,
            wpr_worlds_dir,
            rosbot_desc_dir,
            arm_desc_dir,
        ]
        for variable_name in (
            "IGN_GAZEBO_RESOURCE_PATH",
            "GZ_SIM_RESOURCE_PATH",
            "GAZEBO_MODEL_PATH",
        ):
            existing_path = os.environ.get(variable_name)
            paths = resource_paths + ([existing_path] if existing_path else [])
            actions.append(
                SetEnvironmentVariable(variable_name, os.pathsep.join(paths))
            )
        actions.append(SetEnvironmentVariable("IGN_GAZEBO_OFFLINE", "1"))
    except Exception:
        pass

    # 2. RViz 启动控制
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

    # 3. 硬编码仅使用 example.world 路径
    gz_world_path = os.path.join(WPR_SIMULATION_SHARE, "worlds", "example.world")

    arguments = {
        "rviz": "False",
        "robot_model": "rosbot_xl",
        "configuration": "manipulation",
        "arm_activate": "True",
        "gz_gui": LaunchConfiguration("gz_gui"),
        "gz_world": gz_world_path,
    }

    vendor_simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("rosbot_gazebo"), "launch", "simulation.launch.py"]
            )
        ),
        launch_arguments=arguments.items(),
    )
    actions.append(vendor_simulation)
    return actions


def generate_launch_description() -> LaunchDescription:
    # Ignition Transport is independent from ROS_DOMAIN_ID.  A per-launch
    # partition prevents this simulation from sending its spawn request to a
    # different Gazebo instance running on the same host or network.
    default_gz_partition = f"vector_rosbot_simulation_{uuid.uuid4().hex[:8]}"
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
                default_value="False",
                choices=["true", "false", "True", "False"],
                description="Start RViz with laser scan display.",
            ),
            DeclareLaunchArgument(
                "gz_partition",
                default_value=default_gz_partition,
                description=(
                    "Ignition Transport partition for this simulation. Set an explicit "
                    "value only when coordinating multiple Gazebo instances."
                ),
            ),
            SetEnvironmentVariable("IGN_PARTITION", LaunchConfiguration("gz_partition")),
            DeclareLaunchArgument(
                "gz_gui",
                default_value=gz_gui_with_lidar,
                description="Gazebo GUI configuration.",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
