"""Start the vendor ROSbot XL simulation through one stable team entry point."""

import os
import signal
import time
import uuid
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _process_command_line(pid):
    """Return a process command line without depending on an extra Python package."""
    try:
        with open(f"/proc/{pid}/cmdline", "rb") as cmdline_file:
            return cmdline_file.read().replace(b"\0", b" ").decode(errors="replace")
    except (FileNotFoundError, PermissionError, ProcessLookupError):
        return ""


def _children_of(pid):
    """Return direct Linux child PIDs for a process that may be shutting down."""
    try:
        with open(f"/proc/{pid}/task/{pid}/children", encoding="utf-8") as children_file:
            return [int(child_pid) for child_pid in children_file.read().split()]
    except (FileNotFoundError, PermissionError, ProcessLookupError):
        return []


def _process_tree(root_pid):
    """Return descendants first so Gazebo server and GUI are stopped together."""
    pending = [root_pid]
    process_ids = []
    seen = set()
    while pending:
        pid = pending.pop()
        if pid in seen:
            continue
        seen.add(pid)
        pending.extend(_children_of(pid))
        process_ids.append(pid)
    return list(reversed(process_ids))


def _stop_stale_competition_simulation(world_path):
    """Stop only stale Gazebo processes that run this project's competition world.

    The embedded Gazebo controller manager is named ``/controller_manager``.
    If a previous launch of the same world survives a shutdown, a new spawner
    can connect to that old manager and fail with "Controller already loaded".
    We deliberately match the exact world path rather than killing every
    Gazebo process, so unrelated simulations are left alone.
    """
    stale_roots = []
    for entry in os.scandir("/proc"):
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        if pid == os.getpid():
            continue
        command_line = _process_command_line(pid)
        if world_path in command_line and "ign gazebo" in command_line:
            stale_roots.append(pid)

    stale_pids = []
    for root_pid in stale_roots:
        stale_pids.extend(_process_tree(root_pid))
    stale_pids = sorted(set(stale_pids), reverse=True)

    for pid in stale_pids:
        try:
            os.kill(pid, signal.SIGTERM)
        except ProcessLookupError:
            pass

    # Gazebo occasionally ignores SIGINT while a GUI plugin is closing.  Give
    # it time to exit normally, then force only the remaining matched process.
    deadline = time.monotonic() + 8.0
    while stale_pids and time.monotonic() < deadline:
        stale_pids = [pid for pid in stale_pids if os.path.exists(f"/proc/{pid}")]
        if stale_pids:
            time.sleep(0.1)

    for pid in stale_pids:
        try:
            os.kill(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass

    return stale_roots


def launch_setup(context):
    actions = []

    # 1. 注入所有依赖包的模型与地图环境变量，确保机器人/机械臂 Mesh 都能被找得到
    try:
        wpr_pkg_dir = get_package_share_directory("wpr_simulation_ros2")
        wpr_models_dir = os.path.join(wpr_pkg_dir, "models")
        wpr_worlds_dir = os.path.join(wpr_pkg_dir, "worlds")

        # 增加机械臂和车身 description 包的路径注入
        rosbot_desc_dir = get_package_share_directory("rosbot_description")
        arm_desc_dir = get_package_share_directory("open_manipulator_x_description")

        ign_path = os.environ.get("IGN_GAZEBO_RESOURCE_PATH", "")
        gz_path = os.environ.get("GAZEBO_MODEL_PATH", "")

        resource_paths = f"{ign_path}:{wpr_pkg_dir}:{wpr_models_dir}:{wpr_worlds_dir}:{rosbot_desc_dir}:{arm_desc_dir}"

        actions.append(
            SetEnvironmentVariable(
                "IGN_GAZEBO_RESOURCE_PATH",
                resource_paths,
            )
        )
        actions.append(
            SetEnvironmentVariable(
                "GAZEBO_MODEL_PATH",
                resource_paths,
            )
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

    # 3. World defaults to the organizer's example scene, but a test world can
    # be selected explicitly without changing the vendor launch file.
    wpr_pkg_share = get_package_share_directory("wpr_simulation_ros2")
    gz_world_path = LaunchConfiguration("gz_world").perform(context)
    if not os.path.isabs(gz_world_path):
        raise RuntimeError("gz_world must be an absolute path")
    if not os.path.isfile(gz_world_path):
        raise RuntimeError(f"Gazebo world does not exist: {gz_world_path}")
    stopped_processes = _stop_stale_competition_simulation(gz_world_path)
    if stopped_processes:
        actions.append(
            LogInfo(
                msg=(
                    "Stopped stale Gazebo process(es) for this competition world: "
                    + ", ".join(str(pid) for pid in stopped_processes)
                )
            )
        )

    arguments = {
        "rviz": "false",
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
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "rviz",
                default_value="true",
                choices=["true", "false", "True", "False"],
                description="Start the project RViz configuration.",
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
                default_value=PathJoinSubstitution(
                    [FindPackageShare("husarion_gz_worlds"), "config", "teleop.config"]
                ),
                description="Gazebo GUI configuration.",
            ),
            DeclareLaunchArgument(
                "gz_world",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("wpr_simulation_ros2"), "worlds", "example.world"]
                ),
                description="Absolute path to the Gazebo world to load.",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
