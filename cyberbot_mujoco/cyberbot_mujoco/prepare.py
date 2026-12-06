"""Prepare isolated simulation assets; never discover or configure an MCU."""

from dataclasses import replace
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import yaml

from .model import ACTIVE_JOINTS, JOINT_NAMES, WHEEL_JOINTS, neutral_joint_positions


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


def prepare_robot_model(description_share, directory, *, floor_clearance=0.0001):
    """Align the exported MJCF to the controller and add its neutral keyframe."""
    import mujoco

    source = Path(description_share) / "mjcf/robot.xml"
    robot_path = Path(directory) / "robot.xml"
    scene_path = Path(directory) / "scene.xml"
    neutral = neutral_joint_positions()
    if set(neutral) != set(JOINT_NAMES):
        raise ValueError("Shared-core neutral angles do not match exported MJCF joints")
    root = ET.parse(source).getroot()

    compiler = root.find("compiler")
    if compiler is None:
        raise ValueError("Exported robot MJCF has no compiler element")
    compiler.set("meshdir", str((Path(description_share) / "assets").resolve()))

    # CAD uses +X on the left and -Y forward; the controller and scene use
    # -Y on the left and -X forward. Rotate the contents, not the free body:
    # the runtime IMU is attached to the base body in controller coordinates.
    base_body = root.find("worldbody/body[@name='base']")
    inertial = base_body.find("inertial")
    x, y, z = map(float, inertial.get("pos").split())
    xx, yy, zz, xy, xz, yz = map(float, inertial.get("fullinertia").split())
    inertial.set("pos", f"{y} {-x} {z}")
    inertial.set("fullinertia", f"{yy} {xx} {zz} {-xy} {yz} {-xz}")
    frame = ET.Element("frame", quat="0.7071067811865476 0 0 -0.7071067811865476")
    for child in list(base_body):
        if child.tag not in ("inertial", "freejoint"):
            base_body.remove(child)
            frame.append(child)
    base_body.append(frame)

    # The CAD body poses already close the four-bars at the assembled pose.
    # Express that pose in the legacy joint coordinates used by the controller.
    joints = {joint.get("name"): joint for joint in root.findall("worldbody//joint")}
    for name, angle in neutral.items():
        if name not in joints:
            raise ValueError(f"Exported MJCF is missing joint {name}")
        joints[name].set("ref", str(angle))

    ET.indent(root)
    ET.ElementTree(root).write(robot_path, encoding="utf-8", xml_declaration=True)
    shutil.copyfile(Path(description_share) / "mjcf/scene.xml", scene_path)

    model = mujoco.MjModel.from_xml_path(str(scene_path))
    data = mujoco.MjData(model)
    ground = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "ground")
    if ground < 0:
        raise ValueError("MuJoCo scene has no ground geom")
    wheel_mesh = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_MESH, "wheel_tire")
    wheel_geoms = [index for index in range(model.ngeom)
                   if wheel_mesh >= 0 and model.geom_type[index] == mujoco.mjtGeom.mjGEOM_MESH
                   and model.geom_dataid[index] == wheel_mesh and model.geom_contype[index] != 0]
    if not wheel_geoms:
        raise ValueError("Exported MJCF has no colliding wheel_tire geoms")
    mujoco.mj_forward(model, data)
    wheel_distances = [mujoco.mj_geomDistance(model, data, geom, ground, 10.0, None)
                       for geom in wheel_geoms]
    base = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "base_freejoint")
    if base < 0 or model.jnt_type[base] != mujoco.mjtJoint.mjJNT_FREE:
        raise ValueError("Exported MJCF must have a free base_freejoint")
    qpos = data.qpos.copy()
    free_address = model.jnt_qposadr[base]
    qpos[free_address + 2] += float(floor_clearance) - min(wheel_distances)
    ctrl = [0.0] * model.nu
    for name in ACTIVE_JOINTS:
        joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        actuator = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
        if joint < 0 or actuator < 0:
            raise ValueError(f"Exported MJCF is missing servo joint/actuator {name}")
        ctrl[actuator] = float(qpos[model.jnt_qposadr[joint]])

    keyframes = root.find("keyframe")
    if keyframes is None:
        keyframes = ET.SubElement(root, "keyframe")
    else:
        keyframes.clear()
    ET.SubElement(keyframes, "key", name="neutral",
                  qpos=" ".join(format(float(value), ".16g") for value in qpos),
                  ctrl=" ".join(format(value, ".16g") for value in ctrl))
    ET.indent(root)
    ET.ElementTree(root).write(robot_path, encoding="utf-8", xml_declaration=True)
    # Validate the final include tree before the launch process is started.
    mujoco.MjModel.from_xml_path(str(scene_path))


def prepare_simulation(directory, *, namespace="/sim", headless=False, realtime=True,
                       paused=False, duration_s=0.0, sdf_path=None, model_config=None,
                       tuning_profile=None, disturbance_start_s=-1.0,
                       disturbance_duration_s=0.08, disturbance_force_n=(0.0, 0.0, 0.0),
                       metrics_path=None, video_output=None, video_fps=60.0,
                       video_width=1200, video_height=900):
    """Write a self-contained params file and MJCF in a caller-owned directory."""
    from ament_index_python.packages import get_package_share_directory
    if namespace != "/sim" and not namespace.startswith("/sim/"):
        raise ValueError("Simulation namespaces must be /sim or descendants")
    namespace = namespace.rstrip("/")
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    if sdf_path is None:
        sdf_path = Path(get_package_share_directory("cyberbot_description")) / "sdf/robot.sdf"
    source_share = Path(__file__).resolve().parents[1]
    share = source_share if (source_share / "config/controllers.yaml").is_file() else Path(
        get_package_share_directory("cyberbot_mujoco"))
    description_share = Path(get_package_share_directory("cyberbot_description"))
    if model_config is not None:
        raise ValueError("model_config is not supported with the exported MJCF robot.xml")
    prepare_robot_model(description_share, directory)
    model = directory / "robot.xml"
    scene = directory / "scene.xml"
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
