"""Required headless geometry/physics tests against the actual MuJoCo engine."""

import ctypes
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

try:
    import mujoco
except ImportError as exc:
    raise ImportError("MuJoCo is required for test_model.py; enter the ROS workspace nix-shell") from exc

PACKAGE = Path(__file__).resolve().parents[1]
WORKSPACE = PACKAGE.parent
sys.path.insert(0, str(PACKAGE))
from cyberbot_mujoco.model import (  # noqa: E402
    ACTIVE_JOINTS, JOINT_NAMES, PASSIVE_JOINTS, WHEEL_JOINTS,
    generate_model, initialize_data, load_model, neutral_joint_positions,
)

SDF_PATH = WORKSPACE / "cyberbot_description/sdf/robot.sdf"
SCENE_PATH = WORKSPACE / "cyberbot_description/mjcf/scene.xml"


@pytest.fixture(scope="module")
def helper(tmp_path_factory):
    configured = os.environ.get("CYBERBOT_MODEL_KINEMATICS")
    if configured:
        return Path(configured)
    core = WORKSPACE / "cyberbot_balance"
    executable = tmp_path_factory.mktemp("native_kinematics") / "model_kinematics"
    subprocess.run([os.environ.get("CC", "cc"), "-std=c11", "-Wall", "-Wextra", "-Werror",
                    "-I", str(core / "include"), str(PACKAGE / "tools/model_kinematics.c"),
                    str(core / "src/body_kinematics.c"), "-lm", "-o", str(executable)], check=True)
    return executable


@pytest.fixture(scope="module")
def xml(helper):
    return generate_model(SDF_PATH, kinematics_helper=helper)


@pytest.fixture
def model(xml, tmp_path):
    (tmp_path / "robot.xml").write_text(xml)
    shutil.copyfile(SCENE_PATH, tmp_path / "scene.xml")
    return mujoco.MjModel.from_xml_path(str(tmp_path / "scene.xml"))


def sdf_pose(element):
    """Independent SDF oracle: SciPy fixed-axis XYZ, not generator helpers."""
    values = np.fromstring(element.text, sep=" ")
    result = np.eye(4)
    result[:3, :3] = Rotation.from_euler("xyz", values[3:]).as_matrix()
    result[:3, 3] = values[:3]
    return result


def closure_errors(model, data):
    return [np.linalg.norm(data.site(f"closure_{side}_distal").xpos
                           - data.site(f"closure_{side}_axle").xpos) for side in ("left", "right")]


def test_mass_com_full_inertias_and_tree(model):
    sdf = ET.parse(SDF_PATH).getroot().find("model")
    assert model.nbody == 12  # Eleven actual SDF bodies plus the massless world.
    assert model.njnt == 11 and model.nq == 17 and model.nv == 16
    assert sum(model.body_mass) == pytest.approx(5.21171, abs=1e-10)
    for link in sdf.findall("link"):
        body = model.body(link.get("name"))
        inertial = link.find("inertial")
        pose = sdf_pose(inertial.find("pose"))
        assert body.mass[0] == pytest.approx(float(inertial.findtext("mass")))
        np.testing.assert_allclose(body.ipos, pose[:3, 3], atol=1e-12)
        xx, yy, zz, xy, xz, yz = [float(inertial.findtext("inertia/" + term))
                                  for term in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")]
        tensor = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
        expected = pose[:3, :3] @ tensor @ pose[:3, :3].T
        w, x, y, z = body.iquat
        rotation = Rotation.from_quat([x, y, z, w]).as_matrix()
        actual = rotation @ np.diag(body.inertia) @ rotation.T
        np.testing.assert_allclose(actual, expected, atol=1e-10)
    for joint in sdf.findall("joint"):
        body = model.body(joint.findtext("child"))
        assert body.parentid[0] == model.body(joint.findtext("parent")).id
        np.testing.assert_allclose(model.joint(joint.get("name")).axis, [0, 0, 1], atol=1e-12)


def test_full_rpy_transforms_at_nonzero_joint_angles(model):
    sdf = ET.parse(SDF_PATH).getroot().find("model")
    joints = {j.findtext("child"): j for j in sdf.findall("joint")}
    data = initialize_data(model)
    # Equality forces do not change forward kinematics, even off the manifold.
    values = dict(zip(JOINT_NAMES, np.linspace(-0.35, 0.4, 10)))
    for name, value in values.items():
        data.qpos[model.joint(name).qposadr[0]] = value
    mujoco.mj_forward(model, data)
    expected = {"base": np.eye(4)}
    expected["base"][:3, 3] = data.qpos[:3]

    def transform(name):
        if name not in expected:
            joint = joints[name]
            motion = np.eye(4)
            motion[:3, :3] = Rotation.from_rotvec([0, 0, values[joint.get("name")]]).as_matrix()
            expected[name] = transform(joint.findtext("parent")) @ sdf_pose(joint.find("pose")) @ motion
        return expected[name]

    for link in sdf.findall("link"):
        name = link.get("name")
        target = transform(name)
        np.testing.assert_allclose(data.body(name).xpos, target[:3, 3], atol=1e-12)
        np.testing.assert_allclose(data.body(name).xmat.reshape(3, 3), target[:3, :3], atol=1e-12)


def test_visuals_are_massless_and_resolve_checked_in_meshes(xml):
    root = ET.fromstring(xml)
    assets = root.findall("asset/mesh")
    assert assets and all(Path(asset.get("file")).is_file() for asset in assets)
    visuals = [g for g in root.findall(".//geom") if g.get("type") == "mesh"]
    sdf_visuals = ET.parse(SDF_PATH).getroot().findall("model/link/visual")
    assert len(visuals) == len(sdf_visuals)
    for visual in visuals:
        assert visual.get("contype") == visual.get("conaffinity") == visual.get("mass") == "0"
    for body in root.findall(".//body"):
        source = ET.parse(SDF_PATH).getroot().find(f"model/link[@name='{body.get('name')}']")
        for visual in source.findall("visual"):
            geom = body.find(f"geom[@name='{body.get('name')}_{visual.get('name')}']")
            target = sdf_pose(visual.find("pose"))
            np.testing.assert_allclose(np.fromstring(geom.get("pos"), sep=" "), target[:3, 3], atol=1e-12)
            w, x, y, z = np.fromstring(geom.get("quat"), sep=" ")
            np.testing.assert_allclose(Rotation.from_quat([x, y, z, w]).as_matrix(), target[:3, :3], atol=1e-12)


def test_neutral_and_axial_closure(model, helper):
    data = initialize_data(model)
    neutral = neutral_joint_positions(helper)
    for name, value in neutral.items():
        assert data.qpos[model.joint(name).qposadr[0]] == pytest.approx(value)
    assert model.neq == 2
    assert max(closure_errors(model, data)) < 2e-6
    for side, housing, wheel in (("left", "linkage", "wheel"), ("right", "linkage_2", "wheel_2")):
        anchor = model.site(f"closure_{side}_axle").pos
        axle = model.body(wheel).pos
        np.testing.assert_allclose(anchor[:2], axle[:2], atol=1e-12)
        assert anchor[2] == pytest.approx(-0.023, abs=2e-6)
        assert anchor[2] - axle[2] == pytest.approx(-0.058, abs=2e-6)
    for wheel in ("wheel", "wheel_2"):
        geom = model.geom(f"{wheel}_collision")
        assert geom.type[0] == mujoco.mjtGeom.mjGEOM_CYLINDER
        np.testing.assert_allclose(geom.size[:2], [0.085, 0.018])
        axis_z = abs(data.geom(geom.id).xmat.reshape(3, 3)[2, 2])
        extent = 0.085*np.sqrt(1-axis_z**2) + 0.018*axis_z
        clearance = data.geom(geom.id).xpos[2] - extent
        assert 0.000099 <= clearance < 0.000102


def test_homed_logical_zero_has_horizontal_motor_links(model, helper):
    """Homing zero means all four motor-mounted upper links are horizontal."""
    data = initialize_data(model)
    homed = json.loads(subprocess.run(
        [str(helper), "0", "0"], check=True, capture_output=True, text=True).stdout)
    for name, value in homed.items():
        data.qpos[model.joint(name).qposadr[0]] = value
    mujoco.mj_forward(model, data)
    base_rotation = data.body("base").xmat.reshape(3, 3)
    expected = {
        "leg_top_other": 1,
        "leg_top_motor": -1,
        "leg_top_motor_2": 1,
        "leg_top_other_2": -1,
    }
    for name, direction in expected.items():
        relative = base_rotation.T @ data.body(name).xmat.reshape(3, 3)
        np.testing.assert_allclose(relative[:, 0], [direction, 0, 0], atol=4e-6)
    assert max(closure_errors(model, data)) < 5e-6


def test_closure_grid_uses_shared_core(model, helper):
    data = initialize_data(model)
    for front in np.linspace(-np.pi/4, 0, 5):
        for back in np.linspace(-np.pi/4, 0, 5):
            angles = json.loads(subprocess.run([str(helper), str(front), str(back)],
                                               check=True, capture_output=True, text=True).stdout)
            for name, value in angles.items():
                data.qpos[model.joint(name).qposadr[0]] = value
            mujoco.mj_forward(model, data)
            assert max(closure_errors(model, data)) < 5e-6


def test_bounded_actuators_no_passive_drive(model):
    assert model.nu == 6
    driven = {model.joint(int(joint_id)).name for joint_id in model.actuator_trnid[:, 0]}
    assert driven == set(ACTIVE_JOINTS + WHEEL_JOINTS)
    assert not driven.intersection(PASSIVE_JOINTS)
    data = initialize_data(model)
    data.ctrl[:] = 1000
    mujoco.mj_forward(model, data)
    for name in ACTIVE_JOINTS:
        actuator = model.actuator(name)
        assert actuator.gainprm[0] == 40
        assert actuator.biasprm[2] == -2
        assert actuator.forcelimited[0] and actuator.ctrllimited[0]
        assert abs(data.actuator_force[actuator.id]) <= 10
    for name in WHEEL_JOINTS:
        actuator = model.actuator(name)
        np.testing.assert_array_equal(actuator.ctrlrange, [-4, 4])
        np.testing.assert_array_equal(actuator.forcerange, [-4, 4])
        assert abs(data.actuator_force[actuator.id]) <= 4


def test_freefall_and_zero_effort_are_finite(model):
    data = initialize_data(model)
    model.actuator_gainprm[:] = 0
    model.actuator_biasprm[:] = 0
    model.geom_contype[:] = model.geom_conaffinity[:] = 0
    data.qpos[2] += 1
    mujoco.mj_forward(model, data)
    initial_com = data.subtree_com[model.body("base").id].copy()
    for _ in range(50):
        mujoco.mj_step(model, data)
    mujoco.mj_forward(model, data)
    final_com = data.subtree_com[model.body("base").id]
    # Semi-implicit Euler COM fall: g*dt^2*n*(n+1)/2.
    assert final_com[2] - initial_com[2] == pytest.approx(
        model.opt.gravity[2] * model.opt.timestep**2 * 50 * 51 / 2, abs=2e-5)
    np.testing.assert_allclose(final_com[:2], initial_com[:2], atol=1e-6)
    assert max(closure_errors(model, data)) < 1e-4
    assert np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()
    np.testing.assert_array_equal(data.actuator_force, 0)


def test_passive_closure_under_load_and_floor_contact(model):
    data = initialize_data(model)
    data.xfrc_applied[model.body("base").id, 2] = -10
    touched = set()
    for _ in range(500):
        mujoco.mj_step(model, data)
        assert np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()
        assert max(closure_errors(model, data)) < 0.002
        for contact in data.contact:
            touched.update((model.geom(contact.geom1).name, model.geom(contact.geom2).name))
    assert {"ground", "wheel_collision", "wheel_2_collision"} <= touched
    assert all(warning.number == 0 for warning in data.warning)
    assert data.time == pytest.approx(500 * model.opt.timestep)
    assert data.qpos[2] > 0


def test_zero_effort_contact_is_finite(model):
    data = initialize_data(model)
    model.actuator_gainprm[:] = 0
    model.actuator_biasprm[:] = 0
    contacted = False
    for _ in range(300):
        mujoco.mj_step(model, data)
        contacted |= data.ncon > 0
        assert np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()
        assert max(closure_errors(model, data)) < 0.002
        np.testing.assert_array_equal(data.actuator_force, 0)
    assert contacted
    assert all(warning.number == 0 for warning in data.warning)
    assert data.time == pytest.approx(300 * model.opt.timestep)


def test_config_overrides_and_load_api(tmp_path, helper):
    config = tmp_path / "override.yaml"
    config.write_text("mesh_visuals: false\nbody_collision_proxies: false\nservo_kp: 25.0\n")
    model = load_model(SDF_PATH, config, kinematics_helper=helper)
    assert model.nmesh == 0
    assert mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "base_collision") == -1
    assert model.actuator(ACTIVE_JOINTS[0]).gainprm[0] == 25
    data = initialize_data(model)
    assert initialize_data(model, data) is data
    config.write_text("servo_kp: .inf\n")
    with pytest.raises(ValueError, match="positive and finite"):
        generate_model(SDF_PATH, config, kinematics_helper=helper)


def test_standard_obstacle_lane_is_behind_right_wheel_only():
    root = ET.parse(SCENE_PATH).getroot()
    obstacles = [geom for geom in root.findall("worldbody/geom") if geom.get("name") != "ground"]
    names = {geom.get("name") for geom in obstacles}
    assert {"ramp_2cm_up", "ramp_5cm_up", "ramp_10cm_up", "threshold", "tile_6"} <= names
    positions = [np.fromstring(geom.get("pos"), sep=" ") for geom in obstacles]
    sizes = [np.fromstring(geom.get("size"), sep=" ") for geom in obstacles]
    assert all(position[0] >= 2.0 for position in positions)
    assert all(position[1] == pytest.approx(0.7675) for position in positions)
    assert all(size[1] == pytest.approx(0.65) for size in sizes)
    # Right wheel is over the lane; the inner edge stays well outside the left wheel.
    assert all(position[1] - size[1] <= 0.1825 <= position[1] + size[1]
               for position, size in zip(positions, sizes))
    assert all(-0.1895 < position[1] - size[1]
               for position, size in zip(positions, sizes))
    model = mujoco.MjModel.from_xml_string(xml)
    for name in names:
        geom = model.geom(name)
        assert geom.contype[0] == 1 and geom.conaffinity[0] == 2


def test_generated_robot_model_contains_no_world_geometry(xml):
    robot = ET.fromstring(xml)
    assert robot.find("worldbody/geom") is None
    assert robot.find("worldbody/light") is None
    assert robot.find("worldbody/body") is not None


def test_persistent_scene_contains_world_and_standard_course():
    scene = ET.parse(SCENE_PATH).getroot()
    assert scene.find("include[@file='robot.xml']") is not None
    geoms = {geom.get("name"): geom for geom in scene.findall("worldbody/geom")}
    assert {"ground", "ramp_2cm_up", "ramp_5cm_up", "ramp_10cm_up",
            "threshold", "tile_6"} <= geoms.keys()
    assert geoms["ground"].get("contype") == "1"
    assert geoms["ground"].get("conaffinity") == "2"


def test_rotated_inertial_frame(tmp_path, helper):
    sdf = ET.parse(SDF_PATH)
    inertial = sdf.getroot().find("model/link[@name='base']/inertial")
    inertial.find("pose").text = "0.00170388 -0.00342466 0.102967 0.3 -0.2 0.7"
    path = tmp_path / "robot.sdf"
    sdf.write(path)
    config = tmp_path / "override.yaml"
    config.write_text("mesh_visuals: false\n")
    model = load_model(path, config, kinematics_helper=helper)
    pose = sdf_pose(inertial.find("pose"))
    xx, yy, zz, xy, xz, yz = [float(inertial.findtext("inertia/" + term))
                              for term in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")]
    tensor = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
    w, x, y, z = model.body("base").iquat
    rotation = Rotation.from_quat([x, y, z, w]).as_matrix()
    np.testing.assert_allclose(rotation @ np.diag(model.body("base").inertia) @ rotation.T,
                               pose[:3, :3] @ tensor @ pose[:3, :3].T, atol=1e-10)


def test_installed_description_and_mesh_fallback(tmp_path, helper, monkeypatch):
    from cyberbot_mujoco import model as generator
    shares = {"cyberbot_description": WORKSPACE / "cyberbot_description", "cyberbot_mujoco": PACKAGE}
    monkeypatch.setattr(generator, "_share", lambda package: shares[package])
    default = generator.generate_model(kinematics_helper=helper)
    # A standalone SDF copy has no sibling meshes; resolve them from package share.
    copied_sdf = tmp_path / "robot.sdf"
    copied_sdf.write_text(SDF_PATH.read_text())
    relocated = generator.generate_model(copied_sdf, kinematics_helper=helper)
    assert relocated == default


def test_cli_and_helper_contract(helper):
    result = subprocess.run([str(helper), "not-a-number", "0"], capture_output=True)
    assert result.returncode != 0
    environment = {**os.environ, "PYTHONPATH": str(PACKAGE) + os.pathsep + os.environ.get("PYTHONPATH", "")}
    result = subprocess.run([sys.executable, str(PACKAGE / "tools/generate_model"),
                             "--sdf", str(SDF_PATH), "--kinematics-helper", str(helper)],
                            check=True, capture_output=True, text=True, env=environment)
    assert ET.fromstring(result.stdout).find("keyframe/key[@name='neutral']") is not None


@pytest.fixture(scope="module")
def core_kinematics(tmp_path_factory):
    """Call the real analytic Jacobian, not a Python copy of its equations."""
    core = WORKSPACE / "cyberbot_balance"
    library = tmp_path_factory.mktemp("housing_jacobian") / "kinematics.so"
    subprocess.run([os.environ.get("CC", "cc"), "-shared", "-fPIC", "-std=c11",
                    "-Wall", "-Wextra", "-Werror", "-I", str(core / "include"),
                    str(core / "src/body_kinematics.c"), "-lm", "-o", str(library)], check=True)

    class Pose(ctypes.Structure):
        _fields_ = [(name, ctypes.c_float) for name in ("forward", "height", "alpha")]

    class Velocity(ctypes.Structure):
        _fields_ = [(name, ctypes.c_float) for name in ("forward", "height", "alpha", "beta")]

    state = ctypes.CDLL(str(library)).body_kinematics_state
    state.argtypes = [ctypes.c_float] * 4 + [ctypes.POINTER(Pose), ctypes.POINTER(Velocity)]
    state.restype = ctypes.c_bool

    def evaluate(front, back, front_rate, back_rate):
        pose, velocity = Pose(), Velocity()
        assert state(front, back, front_rate, back_rate, ctypes.byref(pose), ctypes.byref(velocity))
        return pose, velocity

    return evaluate


@pytest.mark.parametrize("front,back", [(-.2, -.4), (-.5, -.3), (-.35, -.35)])
@pytest.mark.parametrize("front_rate,back_rate,pitch_rate,body_forward", [
    (0, 0, .3, 0), (.12, .12, 0, 0), (.12, -.08, 0, 0),
    (-.07, .11, .3, 0), (.15, 0, -.2, .15), (0, .15, .2, -.15),
])
def test_physical_housing_jacobian_and_no_slip(
        model, helper, core_kinematics, front, back, front_rate, back_rate, pitch_rate, body_forward):
    """Differentiate generated engine frames, independently of core housing signs.

    test_description.py independently closes circles directly from SDF poses;
    here the actual MuJoCo frames verify the generator and core agree with that
    physical convention, including the asymmetric left-rear/right-front tree.
    """
    # Shared helper outputs single-precision angles: use a wide enough central
    # difference to keep float quantization below the physical rate tolerances.
    pitch, dt, radius = .08, .01, .085
    data = initialize_data(model)

    def frames(time):
        angles = json.loads(subprocess.run(
            [str(helper), str(front + time * front_rate), str(back + time * back_rate)],
            check=True, capture_output=True, text=True).stdout)
        for name, value in angles.items():
            data.qpos[model.joint(name).qposadr[0]] = value
        angle = pitch + time * pitch_rate
        data.qpos[3:7] = [np.cos(angle/2), 0, np.sin(angle/2), 0]
        data.qpos[0] = -time * body_forward
        mujoco.mj_forward(model, data)
        assert max(closure_errors(model, data)) < 5e-6
        return [(data.body(name).xpos.copy(), data.body(name).xmat.reshape(3, 3).copy())
                for name in ("wheel", "wheel_2")]

    before, current, after = frames(-dt), frames(0), frames(dt)
    pose, velocity = core_kinematics(front, back, front_rate, back_rate)
    # Base origin to axle projection, with physical forward = -world X.
    expected_forward = body_forward - velocity.forward * np.cos(pitch) + velocity.height * np.sin(pitch)
    expected_forward += (pose.forward * np.sin(pitch) + (pose.height - .108809) * np.cos(pitch)) * pitch_rate
    for side, encoder_sign in enumerate((-1, 1)):
        _, rotation = current[side]
        derivative = (after[side][1] - before[side][1]) / (2 * dt)
        skew = derivative @ rotation.T
        omega = np.array([skew[2, 1] - skew[1, 2], skew[0, 2] - skew[2, 0],
                          skew[1, 0] - skew[0, 1]]) / 2
        correction = (velocity.beta if side == 0 else velocity.alpha) - pitch_rate
        assert correction == pytest.approx(-omega[1], abs=1e-4)
        axis = rotation[:, 2]
        np.testing.assert_allclose(axis, [0, -encoder_sign, 0], atol=2e-5)
        axle_velocity = (after[side][0] - before[side][0]) / (2 * dt)
        axle_velocity[2] = 0  # Vertical base motion maintains floor contact.
        model_encoder_rate = (axle_velocity[0] / radius - omega[1]) / axis[1]
        contact_velocity = axle_velocity + np.cross(omega + axis * model_encoder_rate, [0, 0, -radius])
        np.testing.assert_allclose(contact_velocity[:2], 0, atol=2e-6)
        corrected_forward = radius * (encoder_sign * model_encoder_rate + correction)
        assert corrected_forward == pytest.approx(-axle_velocity[0], abs=1e-5)
        assert corrected_forward == pytest.approx(expected_forward, abs=1e-5)
        # Subtract the independently differentiated axle/base displacement:
        # a stationary body must not acquire forward velocity from leg motion.
        assert corrected_forward - (expected_forward - body_forward) == pytest.approx(body_forward, abs=1e-5)
