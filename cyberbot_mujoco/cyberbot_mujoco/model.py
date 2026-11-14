"""Specific conversion of the checked-in Cyberbot SDF, not a general SDF importer.

Neutral joint rotations come exclusively from the shared balance C core. Build
tools/model_kinematics.c with body_kinematics.c, install the executable as
lib/cyberbot_mujoco/model_kinematics, or set CYBERBOT_MODEL_KINEMATICS. Its stdout
contract is a JSON object mapping the ten SDF joint names to radians. Callers may
also supply that mapping as ``neutral_joints`` (for example from a native bridge).
No compiler, ROS node, network connection, or MuJoCo import is needed to generate
XML when the helper is installed. The source SDF and its meshes are read-only.

The legacy core housing-angle convention is deliberately NOT used as a body
orientation: the full SDF RPY chain and model-relative joint rotations define it.
"""

import argparse
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
import yaml

ACTIVE_JOINTS = (
    "joint_left_front", "joint_left_rear", "joint_right_front", "joint_right_rear",
)
PASSIVE_JOINTS = (
    "passive_left_front", "passive_left_rear", "passive_right_front", "passive_right_rear",
)
WHEEL_JOINTS = ("wheel_left", "wheel_right")
JOINT_NAMES = ACTIVE_JOINTS + PASSIVE_JOINTS + WHEEL_JOINTS


def _numbers(value):
    return " ".join(format(float(x), ".16g") for x in np.asarray(value).flat)


def _pose(element):
    values = np.fromstring(element.text or "", sep=" ") if element is not None else np.zeros(6)
    if values.size != 6 or not np.isfinite(values).all():
        raise ValueError("SDF poses must contain six finite XYZ/RPY values")
    x, y, z, roll, pitch, yaw = values
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    result = np.eye(4)
    result[:3, :3] = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                      [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                      [-sp, cp*sr, cp*cr]]
    result[:3, 3] = [x, y, z]
    return result


def _quat(rotation):
    # Eigenvector form avoids cancellation for the SDF's many near-pi rotations.
    r = rotation
    matrix = np.array([
        [r[0, 0]-r[1, 1]-r[2, 2], r[1, 0]+r[0, 1], r[2, 0]+r[0, 2], r[2, 1]-r[1, 2]],
        [r[1, 0]+r[0, 1], r[1, 1]-r[0, 0]-r[2, 2], r[2, 1]+r[1, 2], r[0, 2]-r[2, 0]],
        [r[2, 0]+r[0, 2], r[2, 1]+r[1, 2], r[2, 2]-r[0, 0]-r[1, 1], r[1, 0]-r[0, 1]],
        [r[2, 1]-r[1, 2], r[0, 2]-r[2, 0], r[1, 0]-r[0, 1], np.trace(r)],
    ]) / 3
    q = np.linalg.eigh(matrix)[1][:, -1][[3, 0, 1, 2]]
    return q if q[0] >= 0 else -q


def _attributes(transform):
    return {"pos": _numbers(transform[:3, 3]), "quat": _numbers(_quat(transform[:3, :3]))}


def _share(package):
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory(package))


def _config_path():
    source = Path(__file__).resolve().parents[1] / "config/model.yaml"
    return source if source.is_file() else _share("cyberbot_mujoco") / "config/model.yaml"


def neutral_joint_positions(kinematics_helper=None):
    """Run the native shared-core helper; never substitute Python kinematics."""
    helper = kinematics_helper or os.environ.get("CYBERBOT_MODEL_KINEMATICS")
    if not helper:
        helper = shutil.which("cyberbot_model_kinematics") or shutil.which("model_kinematics")
    if not helper:
        try:
            from ament_index_python.packages import get_package_prefix
            candidate = Path(get_package_prefix("cyberbot_mujoco")) / "lib/cyberbot_mujoco/model_kinematics"
            if candidate.is_file():
                helper = candidate
        except (ImportError, LookupError):
            pass
    if not helper:
        raise RuntimeError("Shared-core model_kinematics helper not found; build/install it or set "
                           "CYBERBOT_MODEL_KINEMATICS to its executable path")
    return json.loads(subprocess.run([str(helper)], check=True, capture_output=True,
                                     text=True, timeout=10).stdout)


def generate_model(sdf_path=None, config_path=None, *, neutral_joints=None, kinematics_helper=None):
    """Return MJCF XML, including a complete ``neutral`` qpos/ctrl keyframe.

    ``config_path`` is a YAML mapping overriding config/model.yaml. Geometry stays
    in SDF link coordinates, with explicit COM/full inertia and massless geoms.
    """
    if sdf_path is None:
        sdf_path = _share("cyberbot_description") / "sdf/robot.sdf"
    sdf_path = Path(sdf_path).resolve()
    config = yaml.safe_load(_config_path().read_text())
    if config_path is not None:
        overrides = yaml.safe_load(Path(config_path).read_text()) or {}
        unknown = overrides.keys() - config.keys()
        if unknown:
            raise ValueError(f"Unknown model configuration keys: {sorted(unknown)}")
        config.update(overrides)
    for name in ("timestep", "wheel_radius", "wheel_half_width", "servo_kp", "servo_kv", "servo_effort_limit"):
        if not math.isfinite(float(config[name])) or config[name] <= 0:
            raise ValueError(f"{name} must be positive and finite")
    for name in ("floor_clearance", "joint_damping", "wheel_damping"):
        if not math.isfinite(float(config[name])) or config[name] < 0:
            raise ValueError(f"{name} must be nonnegative and finite")
    for name in ("gravity", "wheel_center_z"):
        if not math.isfinite(float(config[name])):
            raise ValueError(f"{name} must be finite")
    friction = np.asarray(config["friction"], dtype=float)
    if friction.shape != (3,) or not np.isfinite(friction).all() or (friction < 0).any():
        raise ValueError("friction must contain three nonnegative finite coefficients")
    angles = dict(neutral_joint_positions(kinematics_helper) if neutral_joints is None else neutral_joints)
    if set(angles) != set(JOINT_NAMES) or not all(math.isfinite(float(x)) for x in angles.values()):
        raise ValueError("neutral_joints must map every SDF joint name to a finite radian value")

    sdf = ET.parse(sdf_path).getroot().find("model")
    links = {link.get("name"): link for link in sdf.findall("link")}
    joints = {joint.get("name"): joint for joint in sdf.findall("joint")}
    if len(links) != 11 or set(joints) != set(JOINT_NAMES):
        raise ValueError("Expected the Cyberbot 11-link, 10-joint SDF tree")
    frames = {"__model__": np.eye(4)}
    elements = {**links, **joints}

    def frame(name):
        if name not in frames:
            element = elements[name]
            pose = element.find("pose")
            default = element.findtext("child") if name in joints else "__model__"
            relative = pose.get("relative_to", default) if pose is not None else default
            frames[name] = frame(relative) @ _pose(pose)
        return frames[name]

    for name in elements:
        frame(name)
    root = ET.Element("mujoco", model="cyberbot")
    ET.SubElement(root, "compiler", angle="radian", inertiafromgeom="false", autolimits="true")
    ET.SubElement(root, "option", timestep=str(config["timestep"]),
                  gravity=f"0 0 {config['gravity']}", integrator="implicitfast",
                  solver="Newton", iterations="100", tolerance="1e-10", cone="elliptic")
    assets = ET.SubElement(root, "asset")
    world = ET.SubElement(root, "worldbody")
    ET.SubElement(world, "light", pos="0 -1 3", dir="0 0 -1", diffuse="0.8 0.8 0.8")
    ET.SubElement(world, "geom", name="ground", type="plane", size="10 10 0.1",
                  rgba="0.22 0.25 0.28 1", contype="1", conaffinity="2", friction=_numbers(friction))

    def terrain_box(name, pos, size, rgba, angle=0.0):
        attrs = {"pos": _numbers(pos), "size": _numbers(size), "rgba": rgba}
        if angle:
            attrs["quat"] = _numbers([math.cos(angle / 2), 0, math.sin(angle / 2), 0])
        ET.SubElement(world, "geom", name=name, type="box", contype="1", conaffinity="2",
                      friction=_numbers(friction), **attrs)

    def add_ramp(height, *, prefix="ramp", crest_x=-1.05, center_y=0.0,
                 half_width=0.065):
        # Two inclined panels form a smooth, symmetric obstacle in front of the
        # robot (physical forward is world -X). Their top faces meet at the crest.
        run, thickness = 0.45, 0.01
        angle = math.atan2(height, run)
        length = math.hypot(run, height)
        for name, center_x, panel_angle in (
                (f"{prefix}_up", crest_x + run / 2, angle),
                (f"{prefix}_down", crest_x - run / 2, -angle)):
            normal = np.array([math.sin(panel_angle), 0, math.cos(panel_angle)])
            surface_center = np.array([center_x, center_y, height / 2])
            center = surface_center - normal * thickness / 2
            terrain_box(name, center, [length / 2, half_width, thickness / 2],
                        "0.72 0.42 0.12 1", panel_angle)

    def add_threshold(center_x=-0.75, center_y=0.0, half_width=0.065):
        terrain_box("threshold", [center_x, center_y, 0.01], [0.025, half_width, 0.01],
                    "0.78 0.62 0.22 1")

    def add_tiles(start_x=0.55, center_y=0.0, width=0.13):
        tile_length, gap, height = 0.24, 0.008, 0.003
        for row in range(7):
            x = start_x + tile_length / 2 + row * (tile_length + gap)
            shade = 0.58 if row % 2 else 0.66
            terrain_box(f"tile_{row}", [x, center_y, height / 2],
                        [tile_length / 2, width / 2, height / 2],
                        f"{shade} {shade} {shade + 0.02} 1")

    # Physical reverse is world +X. The narrow course is aligned with the
    # right wheel only; its original inner edge is retained while the course
    # extends ten times as far outwards (+Y), away from the robot body.
    inner_edge_y, course_width = 0.1175, 1.3
    course_center_y, course_half_width = inner_edge_y + course_width / 2, course_width / 2
    add_ramp(0.02, prefix="ramp_2cm", crest_x=2.5, center_y=course_center_y,
             half_width=course_half_width)
    add_ramp(0.05, prefix="ramp_5cm", crest_x=3.85, center_y=course_center_y,
             half_width=course_half_width)
    add_ramp(0.10, prefix="ramp_10cm", crest_x=5.2, center_y=course_center_y,
             half_width=course_half_width)
    add_threshold(6.15, course_center_y, course_half_width)
    add_tiles(6.6, course_center_y, course_width)
    bodies, transforms, order = {}, {}, []
    mesh_names = {}

    def add_link(name, parent_xml, parent_name=None, joint=None):
        transform = frame(name) if parent_name is None else np.linalg.inv(frame(parent_name)) @ frame(name)
        body = ET.SubElement(parent_xml, "body", name=name, **_attributes(transform))
        bodies[name] = body
        moving = transform.copy()
        if joint is None:
            ET.SubElement(body, "freejoint", name="floating_base")
        else:
            joint_name = joint.get("name")
            local = np.linalg.inv(frame(name)) @ frame(joint_name)
            axis = local[:3, :3] @ np.fromstring(joint.findtext("axis/xyz"), sep=" ")
            wheel = joint_name in WHEEL_JOINTS
            attrs = {"limited": "false"} if wheel else {
                "range": f"{joint.findtext('axis/limit/lower')} {joint.findtext('axis/limit/upper')}"}
            ET.SubElement(body, "joint", name=joint_name, type="hinge", pos=_numbers(local[:3, 3]),
                          axis=_numbers(axis), damping=str(config["wheel_damping" if wheel else "joint_damping"]), **attrs)
            order.append(joint_name)
            # Rotate around the actual SDF joint frame, not an assumed body origin.
            axis = axis / np.linalg.norm(axis)
            skew = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
            angle = float(angles[joint_name])
            rotation = np.eye(3) + math.sin(angle)*skew + (1-math.cos(angle))*(skew @ skew)
            motion = np.eye(4)
            motion[:3, :3] = rotation
            motion[:3, 3] = local[:3, 3] - rotation @ local[:3, 3]
            moving = transform @ motion
        transforms[name] = moving if parent_name is None else transforms[parent_name] @ moving
        inertial = links[name].find("inertial")
        inertial_pose = _pose(inertial.find("pose"))
        terms = [float(inertial.findtext("inertia/" + term)) for term in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")]
        xx, yy, zz, xy, xz, yz = terms
        tensor = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
        rotation = inertial_pose[:3, :3]
        tensor = rotation @ tensor @ rotation.T
        ET.SubElement(body, "inertial", pos=_numbers(inertial_pose[:3, 3]), mass=inertial.findtext("mass"),
                      fullinertia=_numbers([tensor[0, 0], tensor[1, 1], tensor[2, 2], tensor[0, 1], tensor[0, 2], tensor[1, 2]]))
        if config["mesh_visuals"]:
            for visual in links[name].findall("visual"):
                uri = visual.findtext("geometry/mesh/uri")
                if not uri:
                    raise ValueError("Expected mesh-only SDF visuals")
                prefix = "model://cyberbot_description/"
                if not uri.startswith(prefix):
                    raise ValueError(f"Unsupported mesh URI: {uri}")
                relative = Path(uri[len(prefix):])
                mesh_path = sdf_path.parent.parent / relative
                if not mesh_path.is_file():
                    mesh_path = _share("cyberbot_description") / relative
                if not mesh_path.is_file():
                    raise FileNotFoundError(mesh_path)
                if uri not in mesh_names:
                    mesh_names[uri] = f"mesh_{len(mesh_names)}"
                    ET.SubElement(assets, "mesh", name=mesh_names[uri], file=str(mesh_path.resolve()))
                ET.SubElement(body, "geom", name=f"{name}_{visual.get('name')}", type="mesh", mesh=mesh_names[uri],
                              **_attributes(_pose(visual.find("pose"))), mass="0", contype="0", conaffinity="0", group="2",
                              rgba=visual.findtext("material/diffuse", "0.6 0.6 0.6 1"))
        if name in ("wheel", "wheel_2"):
            ET.SubElement(body, "geom", name=f"{name}_collision", type="cylinder",
                          pos=f"0 0 {config['wheel_center_z']}", size=_numbers([config["wheel_radius"], config["wheel_half_width"]]),
                          mass="0", contype="2", conaffinity="1", friction=_numbers(friction),
                          condim="6", rgba="0.08 0.08 0.08 1", group="3")
        elif name == "base" and config["body_collision_proxies"]:
            ET.SubElement(body, "geom", name="base_collision", type="box", pos="0 -0.0035 0.09",
                          size="0.10 0.075 0.075", mass="0", contype="2", conaffinity="1", group="3", rgba="0.4 0.5 0.6 0.2")
        for child_joint in joints.values():
            if child_joint.findtext("parent") == name:
                add_link(child_joint.findtext("child"), body, name, child_joint)

    add_link("base", world)
    equality = ET.SubElement(root, "equality")
    for side, straight, housing, wheel_name in (
        ("left", "leg_bottom_other", "linkage", "wheel_left"),
        ("right", "leg_bottom_other_2", "linkage_2", "wheel_right"),
    ):
        distal = np.array([0.18, 0, 0, 1])
        axle_local = (np.linalg.inv(frame(housing)) @ frame(wheel_name))[:3, 3]
        # The checked-in knee offsets are 22 mm (straight) vs 45 mm (housing),
        # and wheel-joint z is +35 mm. Their planes differ by 23+35=58 mm.
        # Project ONLY along the housing axle: never fit away an XZ closure error.
        straight_world = transforms[straight] @ distal
        axle_world = transforms[housing] @ np.r_[axle_local, 1]
        axial_offset = np.dot(straight_world[:3] - axle_world[:3], transforms[housing][:3, 2])
        # Rounded SDF RPY can introduce sub-micron projection noise.
        axial_offset = round(float(axial_offset), 6)
        target = axle_local + np.array([0, 0, axial_offset])
        ET.SubElement(bodies[straight], "site", name=f"closure_{side}_distal", pos=_numbers(distal[:3]), size="0.003")
        ET.SubElement(bodies[housing], "site", name=f"closure_{side}_axle", pos=_numbers(target), size="0.003")
        ET.SubElement(equality, "connect", name=f"closure_{side}", site1=f"closure_{side}_distal",
                      site2=f"closure_{side}_axle", solref="0.004 1", solimp="0.99 0.999 0.0001")
    actuators = ET.SubElement(root, "actuator")
    for name in ACTIVE_JOINTS:
        limit = config["servo_effort_limit"]
        joint = joints[name]
        ET.SubElement(actuators, "position", name=name, joint=name, kp=str(config["servo_kp"]), kv=str(config["servo_kv"]),
                      ctrllimited="true", ctrlrange=f"{joint.findtext('axis/limit/lower')} {joint.findtext('axis/limit/upper')}",
                      forcelimited="true", forcerange=f"{-limit} {limit}")
    for name in WHEEL_JOINTS:
        ET.SubElement(actuators, "motor", name=name, joint=name, gear="1", ctrllimited="true", ctrlrange="-4 4",
                      forcelimited="true", forcerange="-4 4")
    lowest = math.inf
    for name in ("wheel", "wheel_2"):
        transform = transforms[name]
        center = transform @ np.array([0, 0, config["wheel_center_z"], 1])
        axial_z = abs(transform[2, 2])
        extent = config["wheel_radius"] * math.sqrt(max(0, 1-axial_z**2)) + config["wheel_half_width"] * axial_z
        lowest = min(lowest, center[2] - extent)
    base_z = config["floor_clearance"] - lowest
    qpos = [0, 0, base_z, 1, 0, 0, 0] + [angles[name] for name in order]
    ET.SubElement(ET.SubElement(root, "keyframe"), "key", name="neutral", qpos=_numbers(qpos),
                  ctrl=_numbers([angles[name] for name in ACTIVE_JOINTS] + [0, 0]))
    ET.indent(root)
    return ET.tostring(root, encoding="unicode")


def load_model(sdf_path=None, config_path=None, **kwargs):
    """Compile and return an MjModel; generation alone does not import MuJoCo."""
    import mujoco
    return mujoco.MjModel.from_xml_string(generate_model(sdf_path, config_path, **kwargs))


def initialize_data(model, data=None):
    """Reset all state AND servo targets from the neutral keyframe, then forward."""
    import mujoco
    if data is None:
        data = mujoco.MjData(model)
    key = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "neutral")
    if key < 0:
        raise ValueError("Model has no neutral keyframe")
    mujoco.mj_resetDataKeyframe(model, data, key)
    mujoco.mj_forward(model, data)
    return data


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sdf", type=Path)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--kinematics-helper", type=Path)
    parser.add_argument("--output", "-o", type=Path, help="MJCF destination (default: stdout)")
    args = parser.parse_args(argv)
    xml = generate_model(args.sdf, args.config, kinematics_helper=args.kinematics_helper)
    if args.output:
        args.output.write_text(xml + "\n")
    else:
        print(xml)


if __name__ == "__main__":
    main()
