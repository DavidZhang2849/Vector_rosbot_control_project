"""Register the depth camera pixels into the RGB camera optical frame."""

import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    use_sim_time = LaunchConfiguration("use_sim_time")
    local_prefix = (
        Path.home() / ".local" / "ros-depth-image-proc" / "opt" / "ros" / "humble"
    )
    local_environment = []
    if (local_prefix / "share" / "depth_image_proc" / "package.xml").is_file():
        local_environment = [
            SetEnvironmentVariable(
                "AMENT_PREFIX_PATH",
                f"{local_prefix}:{os.environ.get('AMENT_PREFIX_PATH', '')}",
            ),
            SetEnvironmentVariable(
                "LD_LIBRARY_PATH",
                f"{local_prefix / 'lib'}:{os.environ.get('LD_LIBRARY_PATH', '')}",
            ),
        ]
    return LaunchDescription(
        [
            *local_environment,
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("depth_image_topic", default_value="/overhead_camera/depth/image_rect_raw"),
            DeclareLaunchArgument("depth_camera_info_topic", default_value="/overhead_camera/depth/camera_info"),
            DeclareLaunchArgument("color_camera_info_topic", default_value="/overhead_camera/color/camera_info"),
            DeclareLaunchArgument("aligned_depth_topic", default_value="/overhead_camera/aligned_depth_to_color/image_raw"),
            DeclareLaunchArgument("aligned_depth_camera_info_topic", default_value="/overhead_camera/aligned_depth_to_color/camera_info"),
            ComposableNodeContainer(
                name="depth_registration_container",
                namespace="",
                package="rclcpp_components",
                executable="component_container_mt",
                output="screen",
                composable_node_descriptions=[
                    ComposableNode(
                        package="depth_image_proc",
                        plugin="depth_image_proc::RegisterNode",
                        name="depth_registration",
                        parameters=[
                            {
                                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                                "use_rgb_timestamp": True,
                            }
                        ],
                        remappings=[
                            ("depth/image_rect", LaunchConfiguration("depth_image_topic")),
                            ("depth/camera_info", LaunchConfiguration("depth_camera_info_topic")),
                            ("rgb/camera_info", LaunchConfiguration("color_camera_info_topic")),
                            ("depth_registered/image_rect", LaunchConfiguration("aligned_depth_topic")),
                            ("depth_registered/camera_info", LaunchConfiguration("aligned_depth_camera_info_topic")),
                        ],
                    )
                ],
            ),
        ]
    )
