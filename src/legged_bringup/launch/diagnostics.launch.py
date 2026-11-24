"""Show controller diagnostics below launch logs in the same terminal."""
import os
import sys

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from launch import LaunchDescription
from launch.actions import OpaqueFunction, RegisterEventHandler, TimerAction
from launch.event_handlers import OnShutdown
from launch.logging import launch_config
from rclpy.executors import SingleThreadedExecutor
from rich.console import Console
from rich.live import Live
from rich.table import Table

REFRESH_PERIOD = 0.5


def start_diagnostics(_context):
    if not sys.stderr.isatty() or os.environ.get("TERM") == "dumb":
        return []

    ros_context = rclpy.Context()
    rclpy.init(args=[], context=ros_context)
    node = rclpy.create_node("launch_diagnostics", context=ros_context)
    executor = SingleThreadedExecutor(context=ros_context)
    executor.add_node(node)
    latest = DiagnosticStatus()
    diagnostic_time = "Waiting"

    live = Live(console=Console(stderr=True), auto_refresh=False, transient=True)
    handler = launch_config.get_screen_handler()
    original_stream = handler.stream
    live.start()
    # Route existing launch handlers through Live so new logs stay above the table.
    handler.setStream(sys.stderr)

    def receive(message: DiagnosticArray) -> None:
        nonlocal latest, diagnostic_time
        status = next((item for item in message.status if item.name.endswith(": Control loop")), None)
        if status is not None:
            latest = status
            diagnostic_time = f"{message.header.stamp.sec}.{message.header.stamp.nanosec:09d}"

    node.create_subscription(DiagnosticArray, "/diagnostics", receive, 1)

    def refresh(_context):
        executor.spin_once(timeout_sec=0)
        table = Table("Item", "Value")
        table.add_row("Diagnostic time (s)", diagnostic_time)
        for entry in latest.values:
            table.add_row(entry.key, entry.value)
        live.update(table, refresh=True)
        return [TimerAction(period=REFRESH_PERIOD, actions=[OpaqueFunction(function=refresh)])]

    def close(_event, _context):
        handler.setStream(original_stream)
        live.stop()
        executor.shutdown()
        node.destroy_node()
        ros_context.try_shutdown()

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=close, handle_once=True)),
        OpaqueFunction(function=refresh),
    ]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=start_diagnostics)])
