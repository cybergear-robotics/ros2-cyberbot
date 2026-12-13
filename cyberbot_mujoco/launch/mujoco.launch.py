"""Launch only simulated endpoints. No hardware configurator or MCU clients."""

import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from cyberbot_mujoco.prepare import prepare_simulation


def start(context):
    def boolean(name):
        value = LaunchConfiguration(name).perform(context).lower()
        if value not in ("true", "false"):
            raise ValueError(f"{name} must be true or false")
        return value == "true"

    namespace = LaunchConfiguration("namespace").perform(context)
    directory = tempfile.TemporaryDirectory(prefix="cyberbot_mujoco_")
    params = prepare_simulation(
        directory.name, namespace=namespace, headless=boolean("headless"),
        realtime=boolean("realtime"), paused=boolean("paused"),
        duration_s=float(LaunchConfiguration("duration_s").perform(context)),
        tuning_profile=LaunchConfiguration("tuning_profile").perform(context) or None,
        start_at_balance_offset=boolean("start_at_balance_offset"),
        disturbance_start_s=float(LaunchConfiguration("disturbance_start_s").perform(context)),
        disturbance_duration_s=float(LaunchConfiguration("disturbance_duration_s").perform(context)),
        disturbance_force_n=[float(value) for value in
                             LaunchConfiguration("disturbance_force_n").perform(context).split(",")],
        metrics_path=LaunchConfiguration("metrics_path").perform(context) or None,
        stationary_start_s=float(LaunchConfiguration("stationary_start_s").perform(context)),
        video_output=LaunchConfiguration("video_output").perform(context) or None,
        video_fps=float(LaunchConfiguration("video_fps").perform(context)),
        video_width=int(LaunchConfiguration("video_width").perform(context)),
        video_height=int(LaunchConfiguration("video_height").perform(context)))
    simulator = Node(package="cyberbot_mujoco", executable="simulator", namespace=namespace,
                     name="simulator", output="screen", parameters=[str(params)])
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=lambda event, context: directory.cleanup())),
        RegisterEventHandler(OnProcessExit(target_action=simulator, on_exit=[
            EmitEvent(event=Shutdown(reason="MuJoCo simulator exited"))])),
        simulator,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="/sim"),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("realtime", default_value="true"),
        DeclareLaunchArgument("paused", default_value="false"),
        DeclareLaunchArgument("duration_s", default_value="0.0"),
        DeclareLaunchArgument("tuning_profile", default_value=""),
        DeclareLaunchArgument("start_at_balance_offset", default_value="true"),
        DeclareLaunchArgument("disturbance_start_s", default_value="-1.0"),
        DeclareLaunchArgument("disturbance_duration_s", default_value="0.08"),
        DeclareLaunchArgument("disturbance_force_n", default_value="0.0,0.0,0.0"),
        DeclareLaunchArgument("metrics_path", default_value=""),
        DeclareLaunchArgument("stationary_start_s", default_value="-1.0"),
        DeclareLaunchArgument("video_output", default_value=""),
        DeclareLaunchArgument("video_fps", default_value="60.0"),
        DeclareLaunchArgument("video_width", default_value="1200"),
        DeclareLaunchArgument("video_height", default_value="900"),
        OpaqueFunction(function=start),
    ])
