"""Prepare isolated simulation assets; never discover or configure an MCU."""

from dataclasses import replace
from pathlib import Path
import subprocess
import yaml

def prepare_simulation(directory, *, namespace="/sim", headless=False, realtime=True,
                       paused=False, duration_s=0.0,
                       tuning_profile=None, start_at_balance_offset=True, disturbance_start_s=-1.0,
                       disturbance_duration_s=0.08, disturbance_force_n=(0.0, 0.0, 0.0),
                       metrics_path=None, stationary_start_s=-1.0, video_output=None, video_fps=60.0,
                       video_width=1200, video_height=900):
    """Write runtime parameters for the installed MuJoCo scene."""
    from ament_index_python.packages import get_package_share_directory
    if namespace != "/sim" and not namespace.startswith("/sim/"):
        raise ValueError("Simulation namespaces must be /sim or descendants")
    namespace = namespace.rstrip("/")
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    description_share = Path(get_package_share_directory("cyberbot_description"))
    robot_description = (description_share / "urdf/robot.urdf").read_text()
    source_share = Path(__file__).resolve().parents[1]
    share = source_share if (source_share / "config/controllers.yaml").is_file() else Path(
        get_package_share_directory("cyberbot_mujoco"))
    model = description_share / "mjcf/robot.xml"
    scene = description_share / "mjcf/scene.xml"
    from .initial_pose import calculate_initial_pose
    params = directory / "runtime.yaml"
    config = yaml.safe_load((share / "config/controllers.yaml").read_text())
    from tuning.lqr import (DEFAULT_SAMPLE_PERIOD_S, INPUT_NAMES, STATE_NAMES,
                            calculate_discrete_lqr, controller_parameters,
                            parse_robot_mjcf_inertia)
    from tuning.tuning import ROS_CONTROLLER_TUNABLE_PARAMETER_NAMES, TuningConfig, load_profile
    tuning = TuningConfig.defaults()
    if tuning_profile is not None:
        tuning_profile = Path(tuning_profile)
        if not tuning_profile.is_file():
            tuning_profile = share / "config" / tuning_profile
        tuning = load_profile(tuning_profile, defaults=tuning,
                              allowed_parameters=ROS_CONTROLLER_TUNABLE_PARAMETER_NAMES)
    offset_m = tuning.values["balance_offset_m"]
    # Changing the initial pose must not change the controller's offset reference.
    initial_offset_m = offset_m if start_at_balance_offset else 0.0
    try:
        initial_qpos, initial_ctrl = calculate_initial_pose(scene, offset_m=initial_offset_m)
    except subprocess.CalledProcessError as error:
        if initial_offset_m and error.returncode == 1:
            raise ValueError("balance_offset_m is not reachable at neutral height") from error
        raise
    q = tuple(tuning.values[f"cost.q.{name}"] for name in STATE_NAMES)
    r = tuple(tuning.values[f"cost.r.{name}"] for name in INPUT_NAMES)
    lqr_model = replace(tuning.model(), robot=parse_robot_mjcf_inertia(model))
    result = calculate_discrete_lqr(
        lqr_model, DEFAULT_SAMPLE_PERIOD_S, q, r)
    config["balance_controller"]["ros__parameters"].update(
        controller_parameters(result, tuning.values["balance_pitch_rad"]))
    config["balance_controller"]["ros__parameters"]["enabled"] = True
    config["balance_controller"]["ros__parameters"]["balance_offset_m"] = offset_m
    manager = config["controller_manager"]["ros__parameters"]
    for name in ("joint_state_broadcaster", "imu_sensor_broadcaster", "balance_controller"):
        manager[name]["params_file"] = [str(params)]
    manager["joint_state_broadcaster"]["node_options_args"] = [
        "--ros-args", "-r", f"joint_states:={namespace}/joint_state"]
    manager["imu_sensor_broadcaster"]["node_options_args"] = [
        "--ros-args", "-r", f"~/imu:={namespace}/imu/data"]
    manager["balance_controller"]["node_options_args"] = [
        "--ros-args", "-r", f"~/imu:={namespace}/imu/data"]
    config["simulator"] = {"ros__parameters": {
        "namespace": namespace, "model_path": str(scene),
        "initial_qpos": initial_qpos, "initial_ctrl": initial_ctrl,
        "robot_description": robot_description, "headless": headless,
        "realtime": realtime, "paused": paused, "duration_s": duration_s,
        "disturbance_start_s": float(disturbance_start_s),
        "disturbance_duration_s": float(disturbance_duration_s),
        "disturbance_force_n": [float(value) for value in disturbance_force_n],
        "metrics_path": str(metrics_path) if metrics_path is not None else "",
        "stationary_start_s": float(stationary_start_s),
        "video_output": str(video_output) if video_output is not None else "",
        "video_fps": float(video_fps), "video_width": int(video_width),
        "video_height": int(video_height)}}
    params.write_text(yaml.safe_dump({f"{namespace}/{name}": values for name, values in config.items()}))
    return params
