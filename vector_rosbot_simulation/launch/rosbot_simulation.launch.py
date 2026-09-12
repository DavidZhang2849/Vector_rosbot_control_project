"""Start the vendor ROSbot XL simulation through one stable team entry point."""

import os
import signal
import time
import uuid
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
"""Start ROSbot XL in the WPR world used by the saved navigation map."""

import os
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_prefix,
    get_package_share_directory,
)
from launch import LaunchDescription, LaunchService
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetRemap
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


def default_wpr_share() -> str:
    """Resolve the WPR assets, including this machine's separate workspace."""
    try:
        return get_package_share_directory("wpr_simulation_ros2")
    except PackageNotFoundError:
        return str(
            Path.home()
            / "wpr_ros2_ws"
            / "install"
            / "wpr_simulation_ros2"
            / "share"
            / "wpr_simulation_ros2"
        )


def launch_setup(context):
    wpr_share = Path(
        LaunchConfiguration("wpr_share").perform(context)
    ).expanduser()
    if not (wpr_share / "models").is_dir():
        raise RuntimeError(
            f"WPR model directory does not exist: {wpr_share / 'models'}. "
            "Source the WPR workspace or pass wpr_share:=<package-share-path>."
        )

    gz_world_value = LaunchConfiguration("gz_world").perform(context).strip()
    if gz_world_value in ("", "default", "vendor"):
        gz_world = wpr_share / "worlds" / "example.world"
    else:
        gz_world = Path(gz_world_value).expanduser()
    if not gz_world.is_file():
        raise RuntimeError(
            f"Gazebo world does not exist: {gz_world}. "
            "Pass gz_world:=/absolute/path/to/world.sdf."
        )

    try:
        world_element = ET.parse(gz_world).getroot().find("world")
        world_name = world_element.attrib["name"]
    except (ET.ParseError, AttributeError, KeyError) as error:
        raise RuntimeError(
            f"Cannot determine Gazebo world name from {gz_world}: {error}"
        ) from error

    map_file = Path(
        LaunchConfiguration("map_file").perform(context)
    ).expanduser()
    if not map_file.is_file():
        raise RuntimeError(
            f"Synthetic lidar map does not exist: {map_file}. "
            "Pass map_file:=/absolute/path/to/map.yaml."
        )

    headless = (
        LaunchConfiguration("gz_headless_mode").perform(context).lower()
        == "true"
    )
    gz_log_level = LaunchConfiguration("gz_log_level").perform(context)
    gz_gui = LaunchConfiguration("gz_gui").perform(context).strip()

    # The vendor NVIDIA/PRIME/EGL overrides are only valid while the NVIDIA
    # kernel driver exposes its device nodes.  When the driver is loaded but
    # /dev/nvidia0 is missing (observed after a kernel/driver mismatch on this
    # machine) forcing __GLX_VENDOR_LIBRARY_NAME=nvidia makes every GLX/EGL
    # client fail with "BadValue" and makes the Gazebo server abort while it
    # initialises the gpu_lidar render window.  Keep the compatibility measure
    # for a healthy driver, and fall back to the desktop's own renderer when it
    # is not usable.  "auto" inspects the device nodes; "true"/"false" force it.
    nvidia_prime = LaunchConfiguration("nvidia_prime").perform(context).strip().lower()
    if nvidia_prime == "auto":
        apply_nvidia_env = Path("/dev/nvidia0").exists() and Path(
            "/dev/nvidiactl"
        ).exists()
    else:
        apply_nvidia_env = nvidia_prime == "true"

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
    # Add our CPU sensor to a temporary world, preserving the vendor assets.
    # Keeping it independent from map_lidar makes newly spawned collisions
    # visible even when gpu_lidar is unavailable on this machine.
    world_tree = ET.parse(gz_world)
    world_element = world_tree.getroot().find("world")
    library = (
        Path(get_package_prefix("vector_rosbot_simulation"))
        / "lib" / "libvector_obstacle_scan.so"
    )
    if not library.is_file():
        raise RuntimeError(f"Build vector_rosbot_simulation first; missing {library}")
    plugin = ET.SubElement(world_element, "plugin", {
        "filename": str(library),
        "name": "vector_rosbot_simulation::ObstacleScan",
    })
    for key, value in {
        "model_name": "rosbot", "frame_id": "base_link",
        "topic": "/vector/scan_obstacles", "rate": "20.0",
        "samples": "720", "max_range": "3.5",
        "min_height": LaunchConfiguration("obstacle_min_height").perform(context),
        "max_height": LaunchConfiguration("obstacle_max_height").perform(context),
        "unknown_geometry_size": LaunchConfiguration(
            "obstacle_unknown_geometry_size"
        ).perform(context),
    }.items():
        ET.SubElement(plugin, key).text = value
    if LaunchConfiguration("gpu_sensors").perform(context).lower() == "false":
        for element in list(world_element.findall("plugin")):
            if element.get("name", "").endswith("::Sensors"):
                world_element.remove(element)
    # Preserve relative world resource URIs after moving the generated file.
    for uri in world_tree.iter("uri"):
        value = (uri.text or "").strip()
        if value and "://" not in value and not Path(value).is_absolute():
            uri.text = str((gz_world.parent / value).resolve())
    generated_world = tempfile.TemporaryDirectory(prefix="vector_obstacles_")
    gz_world = Path(generated_world.name) / "world.sdf"
    world_tree.write(gz_world, encoding="utf-8", xml_declaration=True)
    actions.append(RegisterEventHandler(OnShutdown(on_shutdown=[
        OpaqueFunction(function=lambda context: generated_world.cleanup() or [])
    ])))
    actions.append(Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="gz_obstacle_scan_bridge",
        arguments=["/vector/scan_obstacles@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan"],
        remappings=[("/vector/scan_obstacles", "/scan_obstacles")],
        output="screen",
    ))
    if apply_nvidia_env:
        actions.extend(
            [
                SetEnvironmentVariable(
                    name="__GLX_VENDOR_LIBRARY_NAME", value="nvidia"
                ),
                SetEnvironmentVariable(name="__NV_PRIME_RENDER_OFFLOAD", value="1"),
                SetEnvironmentVariable(name="DRI_PRIME", value="1"),
                SetEnvironmentVariable(
                    name="__EGL_VENDOR_LIBRARY_FILENAMES",
                    value="/usr/share/glvnd/egl_vendor.d/10_nvidia.json",
                ),
            ]
        )
        print(
            "[rosbot_simulation] NVIDIA/PRIME/EGL offload environment enabled "
            "(/dev/nvidia0 present)."
        )
    else:
        print(
            "[rosbot_simulation] NVIDIA/PRIME/EGL offload environment NOT applied "
            f"(nvidia_prime={nvidia_prime}, /dev/nvidia0 "
            f"{'present' if Path('/dev/nvidia0').exists() else 'missing'}); "
            "using the desktop renderer."
        )

    ros_gz_launch = PythonLaunchDescriptionSource(
        PathJoinSubstitution(
            [FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"]
        )
    )
    actions.extend(
        [
            # Keep the simulation server independent from the GUI. On this
        # machine, starting both in one Gazebo process can block world loading
        # in the renderer, so ros2_control never creates controller_manager.
        IncludeLaunchDescription(
            ros_gz_launch,
            launch_arguments={
                "gz_args": (
                    f"--headless-rendering -s -r -v {gz_log_level} {gz_world}"
                ),
                "on_exit_shutdown": "true",
            }.items(),
        ),
        # The vendor spawn launch bridges robot topics but not Gazebo /clock.
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="gz_bridge",
            parameters=[
                {
                    "config_file": PathJoinSubstitution(
                        [
                            FindPackageShare("rosbot_gazebo"),
                            "config",
                            "gz_bridge.yaml",
                        ]
                    )
                }
            ],
        ),
        # Feed the synthetic lidar from Gazebo ground truth, not from AMCL's
        # own map transform. The latter would hide localisation drift.
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="gz_ground_truth_bridge",
            arguments=[
                f"/world/{world_name}/dynamic_pose/info"
                "@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V"
            ],
            remappings=[
                (
                    f"/world/{world_name}/dynamic_pose/info",
                    "/gazebo/dynamic_pose",
                )
            ],
            output="screen",
        ),
        # The simulated IMU is all zeros, so keep only the vendor EKF's TF
        # off the navigation tree and publish wheel odometry below.  Keep the
        # invalid Gazebo gpu_lidar stream separate as well, so /scan has one
        # deterministic publisher.  These rules must remain in the parent
        # scope: the vendor controller starts from a timer and needs its launch
        # arguments after the include has been expanded.
        SetRemap(src="ekf_node:/tf", dst="/tf_vendor_ekf"),
        SetRemap(src="LDR06_gz_bridge:/scan", dst="/scan_gazebo"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution(
                    [
                        FindPackageShare("rosbot_gazebo"),
                        "launch",
                        "spawn_robot.launch.py",
                    ]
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
        ),
        Node(
            package="vector_rosbot_mapping",
            executable="wheel_odometry_tf",
            parameters=[
                {
                    "use_sim_time": True,
                    "publish_rate": float(
                        LaunchConfiguration("odom_tf_rate").perform(context)
                    ),
                }
            ],
            output="screen",
        ),
        # The local RTX 50xx setup does not return usable gpu_lidar ranges.
        # Raycasting the matching offline map provides deterministic /scan.
        Node(
            package="vector_rosbot_mapping",
            executable="map_lidar",
            parameters=[
                {
                    "map_file": str(map_file),
                    "use_sim_time": True,
                    "rate": float(
                        LaunchConfiguration("lidar_rate").perform(context)
                    ),
                    "world_origin_x": float(
                        LaunchConfiguration("map_world_origin_x").perform(context)
                    ),
                    "world_origin_y": float(
                        LaunchConfiguration("map_world_origin_y").perform(context)
                    ),
                    "world_origin_yaw": float(
                        LaunchConfiguration("map_world_origin_yaw").perform(context)
                    ),
                }
            ],
            output="screen",
        ),
        ]
    )

    if not headless:
        gui_args = "-g"
        if gz_gui:
            gui_args += f" --gui-config {gz_gui}"
        actions.insert(
            1,
            TimerAction(
                period=2.0,
                actions=[
                    IncludeLaunchDescription(
                        ros_gz_launch,
                        launch_arguments={
                            "gz_args": gui_args,
                            "on_exit_shutdown": "false",
                        }.items(),
                    )
                ],
            ),
        )

    if LaunchConfiguration("rviz").perform(context).lower() == "true":
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="vector_simulation_rviz",
                arguments=[
                    "-d",
                    PathJoinSubstitution(
                        [
                            FindPackageShare("vector_rosbot_simulation"),
                            "config",
                            "lidar.rviz",
                        ]
                    ),
                ],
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
    vendor_gz_gui = PathJoinSubstitution(
        [FindPackageShare("husarion_gz_worlds"), "config", "teleop.config"]
    )
    wpr_share = default_wpr_share()
    # Give every ros2 launch invocation its own Gazebo Transport namespace.
    # Otherwise, a Gazebo process left behind by an interrupted launch can
    # answer the new spawn request for the same world name. The new server then
    # has no robot and never exposes /controller_manager/list_controllers.
    default_gz_partition = f"vector_rosbot_{os.getpid()}"

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "gz_partition",
                default_value=default_gz_partition,
                description=(
                    "Gazebo Transport partition; unique by default so stale "
                    "simulators cannot capture spawn requests."
                ),
            ),
            SetEnvironmentVariable(
                name="IGN_PARTITION",
                value=LaunchConfiguration("gz_partition"),
            ),
            SetEnvironmentVariable(
                name="GZ_PARTITION",
                value=LaunchConfiguration("gz_partition"),
            ),
            DeclareLaunchArgument(
                "wpr_share",
                default_value=wpr_share,
                description="Share directory of the installed wpr_simulation_ros2 package.",
            ),
            # Resolve model:// assets in example.world while retaining vendor paths.
            AppendEnvironmentVariable(
                "IGN_GAZEBO_RESOURCE_PATH",
                value=PathJoinSubstitution(
                    [LaunchConfiguration("wpr_share"), "models"]
                ),
                prepend=True,
            ),
            AppendEnvironmentVariable(
                "GZ_SIM_RESOURCE_PATH",
                value=PathJoinSubstitution(
                    [LaunchConfiguration("wpr_share"), "models"]
                ),
                prepend=True,
            ),
            # Required by this machine's hybrid NVIDIA graphics setup.
            SetEnvironmentVariable(
                name="__GLX_VENDOR_LIBRARY_NAME", value="nvidia"
            ),
            SetEnvironmentVariable(name="__NV_PRIME_RENDER_OFFLOAD", value="1"),
            SetEnvironmentVariable(name="DRI_PRIME", value="1"),
            SetEnvironmentVariable(
                name="__EGL_VENDOR_LIBRARY_FILENAMES",
                value="/usr/share/glvnd/egl_vendor.d/10_nvidia.json",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="false",
                choices=["true", "false", "True", "False"],
                description="Start the project RViz configuration.",
                description="Start a scan-only RViz; navigation has its own RViz.",
            ),
            DeclareLaunchArgument(
                "gz_partition",
                default_value=default_gz_partition,
                "gz_gui",
                default_value=vendor_gz_gui,
                description="Gazebo GUI configuration.",
            ),
            DeclareLaunchArgument(
                "gz_world",
                default_value=PathJoinSubstitution(
                    [LaunchConfiguration("wpr_share"), "worlds", "example.world"]
                ),
                description="World matching map_file; default/vendor select WPR example.world.",
            ),
            DeclareLaunchArgument(
                "gz_log_level",
                default_value="1",
                choices=["0", "1", "2", "3", "4"],
            ),
            DeclareLaunchArgument(
                "gz_headless_mode",
                default_value="False",
                choices=["true", "false", "True", "False"],
                description="Use server-only Gazebo; defaults to the Gazebo GUI.",
            ),
            DeclareLaunchArgument(
                "nvidia_prime",
                default_value="auto",
                choices=["auto", "true", "false"],
                description=(
                    "Apply the NVIDIA/PRIME/EGL render-offload environment. "
                    "'auto' enables it only when /dev/nvidia0 and /dev/nvidiactl "
                    "exist, which is required for the offload to be usable."
                ),
            ),
            DeclareLaunchArgument(
                "gpu_sensors",
                default_value="true",
                choices=["true", "false"],
                description=(
                    "Enable Gazebo GPU cameras/lidar. Set false if the renderer "
                    "crashes; CPU obstacle scans and map_lidar remain available."
                ),
            ),
            DeclareLaunchArgument(
                "obstacle_min_height", default_value="0.03",
                description="Bottom of CPU obstacle detection band above base_link (m).",
            ),
            DeclareLaunchArgument(
                "obstacle_max_height", default_value="0.6",
                description="Top of CPU obstacle detection band above base_link (m).",
            ),
            DeclareLaunchArgument(
                "obstacle_unknown_geometry_size", default_value="1.0",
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
                    "Conservative cubic fallback size for an unresolvable "
                    "collision geometry (m); scanning continues with a warning."
                ),
            ),
            DeclareLaunchArgument(
                "map_file",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("wpr_simulation_ros2"), "worlds", "example.world"]
                ),
                description="Absolute path to the Gazebo world to load.",
                    [
                        FindPackageShare("vector_rosbot_mapping"),
                        "maps",
                        "example_map.yaml",
                    ]
                ),
                description="Map matching gz_world, used by the synthetic lidar.",
            ),
            DeclareLaunchArgument(
                "lidar_rate",
                # Raised from 30 Hz: a ground-truth stream of ~59 Hz is available,
                # and AMCL can only correct once per new scan, so at 0.5 rad/s the
                # localisation yaw error is quantised at wz/f_scan = 0.96 deg per
                # scan.  The measured AMCL yaw error during a 180 deg in-place
                # turn (rms 1.0 deg at 30 Hz) matches that number, so doubling the
                # rate directly halves it.
                default_value="60.0",
                description=(
                    "Synthetic lidar rate in Hz; AMCL can update at most once "
                    "per new scan. Cannot exceed the ground-truth stream rate "
                    "(~59 Hz here)."
                ),
            ),
            DeclareLaunchArgument(
                "odom_tf_rate",
                default_value="100.0",
                description=(
                    "Interpolated odom -> base_link TF rate in Hz; must be at "
                    "least as high as lidar_rate (60 Hz now, so 100 Hz keeps the "
                    "documented margin)."
                ),
            ),
            DeclareLaunchArgument("robot_model", default_value="rosbot_xl"),
            DeclareLaunchArgument("configuration", default_value="manipulation"),
            DeclareLaunchArgument("arm_activate", default_value="True"),
            # The robot spawn is independent of the fixed map/world alignment.
            DeclareLaunchArgument("x", default_value="-4.0"),
            DeclareLaunchArgument("y", default_value="-0.5"),
            DeclareLaunchArgument("z", default_value="0.10"),
            DeclareLaunchArgument("yaw", default_value="0.0"),
            # Fixed transform from the example_map origin to the Gazebo world.
            # Keep this separate from x/y/yaw: those values are the robot's
            # actual spawn pose and may be changed independently.
            DeclareLaunchArgument(
                "map_world_origin_x",
                default_value="-1.0",
                description="Gazebo world x coordinate of example_map (0, 0).",
            ),
            DeclareLaunchArgument(
                "map_world_origin_y",
                default_value="-2.0",
                description="Gazebo world y coordinate of example_map (0, 0).",
            ),
            DeclareLaunchArgument(
                "map_world_origin_yaw",
                default_value="0.0",
                description="Yaw of example_map in the Gazebo world.",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )


if __name__ == "__main__":
    launch_service = LaunchService()
    launch_service.include_launch_description(generate_launch_description())
    raise SystemExit(launch_service.run())
