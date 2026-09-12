"""Exercise velocity forwarding and fail-stop without any base-control topics."""

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import LaserScan

from vector_rosbot_navigation.scan_watchdog import ScanWatchdog


def test_missing_scene_scan_stops_commands_and_fresh_scan_restores_them():
    rclpy.init(args=[
        "--ros-args",
        "-r", "/vector/cmd_vel_smoothed:=/watchdog_test/input",
        "-r", "/vector/cmd_vel_raw:=/watchdog_test/output",
        "-r", "/scan:=/watchdog_test/scan",
        "-r", "/scan_obstacles:=/watchdog_test/scene",
    ])
    guard = ScanWatchdog()
    probe = rclpy.create_node("watchdog_test_probe")
    executor = SingleThreadedExecutor()
    executor.add_node(guard)
    executor.add_node(probe)
    output = []
    subscription = probe.create_subscription(
        Twist, "/watchdog_test/output", lambda msg: output.append(msg.linear.x), 10
    )
    command_pub = probe.create_publisher(Twist, "/watchdog_test/input", 10)
    scan_pub = probe.create_publisher(LaserScan, "/watchdog_test/scan", 10)
    scene_pub = probe.create_publisher(LaserScan, "/watchdog_test/scene", 10)
    command = Twist()
    command.linear.x = 0.1

    def step(scene=False, delayed=False, invalid=False):
        scan = LaserScan()
        scan.header.stamp = probe.get_clock().now().to_msg()
        scan.range_min = 0.05
        scan.range_max = 3.5
        scan.ranges = [math.inf]
        scan_pub.publish(scan)
        if scene:
            if delayed:
                scan.header.stamp.sec -= 1
            if invalid:
                scan.ranges = [math.nan]
            scene_pub.publish(scan)
        command_pub.publish(command)
        executor.spin_once(timeout_sec=0.01)

    def until(predicate, **kwargs):
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            step(**kwargs)
            if predicate():
                return
            time.sleep(0.01)
        raise AssertionError(f"Watchdog condition not reached; output={output[-5:]}")

    try:
        until(lambda: bool(output) and output[-1] == 0.0)
        until(lambda: output[-1] == 0.1, scene=True)
        # Keep controller/recovery commands and map scans flowing while the
        # live obstacle source disappears. They must not bypass the stop.
        until(lambda: output[-1] == 0.0)
        until(lambda: output[-1] == 0.1, scene=True)
        until(lambda: output[-1] == 0.0, scene=True, delayed=True)
        until(lambda: output[-1] == 0.1, scene=True)
        until(lambda: output[-1] == 0.0, scene=True, invalid=True)
    finally:
        executor.shutdown()
        probe.destroy_subscription(subscription)
        probe.destroy_node()
        guard.destroy_node()
        rclpy.shutdown()
