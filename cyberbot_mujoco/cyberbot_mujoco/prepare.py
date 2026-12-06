"""Prepare isolated simulation assets; never discover or configure an MCU."""

from dataclasses import replace
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml

from .model import ACTIVE_JOINTS, WHEEL_JOINTS


def hardware_description(sdf_path):
    """Retain the SDF tree coordinates; closure is physical MJCF, not URDF."""
    model = ET.parse(sdf_path).getroot().find("model")
    robot = ET.Element("robot", name="cyberbot")
    for link in model.findall("link"):
        ET.SubElement(robot, "link", name=link.get("name"))
    for joint in model.findall("joint"):
        name = joint.get("name")
        target = ET.SubElement(robot, "joint", name=name,
                               type="continuous" if name in WHEEL_JOINTS else "revolute")
        ET.SubElement(target, "parent", link=joint.findtext("parent"))
        ET.SubElement(target, "child", link=joint.findtext("child"))
        pose = joint.findtext("pose").split()
        ET.SubElement(target, "origin", xyz=" ".join(pose[:3]), rpy=" ".join(pose[3:]))
        ET.SubElement(target, "axis", xyz=joint.findtext("axis/xyz"))
        limits = {"effort": joint.findtext("axis/limit/effort"),
                  "velocity": "30" if name in ACTIVE_JOINTS else joint.findtext("axis/limit/velocity")}
        if name not in WHEEL_JOINTS:
            limits.update(lower=joint.findtext("axis/limit/lower"), upper=joint.findtext("axis/limit/upper"))
        ET.SubElement(target, "limit", **limits)
    control = ET.SubElement(robot, "ros2_control", name="MujocoSystem", type="system")
    ET.SubElement(ET.SubElement(control, "hardware"), "plugin").text = "cyberbot_mujoco/MujocoSystem"
    for joint in model.findall("joint"):
        name = joint.get("name")
        target = ET.SubElement(control, "joint", name=name)
        for interface in ("position", "velocity", "effort"):
            ET.SubElement(target, "state_interface", name=interface)
        if name in ACTIVE_JOINTS or name in WHEEL_JOINTS:
            ET.SubElement(target, "command_interface",
                          name="position" if name in ACTIVE_JOINTS else "effort")
    imu = ET.SubElement(control, "sensor", name="imu")
    for group, axes in (("orientation", "xyzw"), ("angular_velocity", "xyz"),
                        ("linear_acceleration", "xyz")):
        for axis in axes:
            ET.SubElement(imu, "state_interface", name=f"{group}.{axis}")
    return ET.tostring(robot, encoding="unicode")


def prepare_simulation(directory, *, namespace="/sim", headless=False, realtime=True,
                       paused=False, duration_s=0.0, sdf_path=None, model_config=None,
                       tuning_profile=None, disturbance_start_s=-1.0,
                       disturbance_duration_s=0.08, disturbance_force_n=(0.0, 0.0, 0.0),
                       metrics_path=None, video_output=None, video_fps=60.0,
                       video_width=1200, video_height=900):
    """Write runtime parameters for the installed MuJoCo scene."""
    from ament_index_python.packages import get_package_share_directory
    if namespace != "/sim" and not namespace.startswith("/sim/"):
        raise ValueError("Simulation namespaces must be /sim or descendants")
    namespace = namespace.rstrip("/")
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    description_share = Path(get_package_share_directory("cyberbot_description"))
    if sdf_path is None:
        sdf_path = description_share / "sdf/robot.sdf"
    source_share = Path(__file__).resolve().parents[1]
    share = source_share if (source_share / "config/controllers.yaml").is_file() else Path(
        get_package_share_directory("cyberbot_mujoco"))
    if model_config is not None:
        raise ValueError("model_config is not supported with the exported MJCF robot.xml")
    model = description_share / "mjcf/robot.xml"
    scene = description_share / "mjcf/scene.xml"
    from .initial_pose import calculate_initial_pose
    initial_qpos, initial_ctrl = calculate_initial_pose(scene)
    params = directory / "runtime.yaml"
    config = yaml.safe_load((share / "config/controllers.yaml").read_text())
    from tuning.lqr import (DEFAULT_SAMPLE_PERIOD_S, INPUT_NAMES, STATE_NAMES,
                            calculate_discrete_lqr, controller_parameters,
                            parse_robot_mjcf_inertia)
    from tuning.tuning import TUNABLE_PARAMETER_NAMES, TuningConfig, load_profile
    tuning = TuningConfig.defaults()
    if tuning_profile is not None:
        tuning_profile = Path(tuning_profile)
        if not tuning_profile.is_file():
            tuning_profile = share / "config" / tuning_profile
        tuning = load_profile(tuning_profile, defaults=tuning,
                              allowed_parameters=TUNABLE_PARAMETER_NAMES)
    q = tuple(tuning.values[f"cost.q.{name}"] for name in STATE_NAMES)
    r = tuple(tuning.values[f"cost.r.{name}"] for name in INPUT_NAMES)
    lqr_model = replace(tuning.model(), robot=parse_robot_mjcf_inertia(model))
    result = calculate_discrete_lqr(
        lqr_model, DEFAULT_SAMPLE_PERIOD_S, q, r)
    config["balance_controller"]["ros__parameters"].update(
        controller_parameters(result, tuning.values["balance_pitch_rad"]))
    config["balance_controller"]["ros__parameters"]["enabled"] = True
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
        "robot_description": hardware_description(sdf_path), "headless": headless,
        "realtime": realtime, "paused": paused, "duration_s": duration_s,
        "disturbance_start_s": float(disturbance_start_s),
        "disturbance_duration_s": float(disturbance_duration_s),
        "disturbance_force_n": [float(value) for value in disturbance_force_n],
        "metrics_path": str(metrics_path) if metrics_path is not None else "",
        "video_output": str(video_output) if video_output is not None else "",
        "video_fps": float(video_fps), "video_width": int(video_width),
        "video_height": int(video_height)}}
    params.write_text(yaml.safe_dump({f"{namespace}/{name}": values for name, values in config.items()}))
    return params
