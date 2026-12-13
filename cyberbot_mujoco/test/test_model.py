"""Check the exported scene used by the installed simulator."""

import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import pytest
import yaml
from ament_index_python.packages import get_package_share_directory

from cyberbot_mujoco import equilibrium
from cyberbot_mujoco.initial_pose import calculate_initial_pose
from cyberbot_mujoco.kinematics import ACTIVE_JOINTS, JOINT_NAMES, WHEEL_JOINTS


@pytest.fixture(scope="module")
def scene():
    return Path(get_package_share_directory("cyberbot_description")) / "mjcf/scene.xml"


@pytest.fixture(scope="module")
def model(scene):
    return mujoco.MjModel.from_xml_path(str(scene))


def test_exported_joint_and_actuator_contract(model):
    assert {model.joint(i).name for i in range(model.njnt)} == {*JOINT_NAMES, "base_freejoint"}
    assert {model.actuator(i).name for i in range(model.nu)} == {*ACTIVE_JOINTS, *WHEEL_JOINTS}
    assert model.jnt_type[model.joint("base_freejoint").id] == mujoco.mjtJoint.mjJNT_FREE
    assert model.neq == 4
    assert np.all(model.body_mass[1:] > 0)
    assert np.all(model.body_inertia[1:] > 0)

    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    for side, direction in (("left", 1), ("right", -1)):
        front = data.joint(f"joint_{side}_front").xanchor
        rear = data.joint(f"joint_{side}_rear").xanchor
        assert front - rear == pytest.approx([-0.1, 0, 0], abs=1e-5)
        assert data.joint(f"wheel_{side}").xaxis == pytest.approx([0, direction, 0], abs=1e-5)


def test_initial_pose_clears_ground(scene, model):
    data = mujoco.MjData(model)
    data.qpos[:], data.ctrl[:] = calculate_initial_pose(scene)
    mujoco.mj_forward(model, data)
    tire = model.mesh("wheel_tire").id
    wheels = np.flatnonzero((model.geom_type == mujoco.mjtGeom.mjGEOM_MESH)
                            & (model.geom_dataid == tire) & (model.geom_contype != 0))
    assert len(wheels) == 2
    ground = model.geom("ground").id
    distances = [mujoco.mj_geomDistance(model, data, int(wheel), ground, 10.0, None)
                 for wheel in wheels]
    assert min(distances) == pytest.approx(0.0001, abs=1e-6)
    assert max(distances) < 0.01


def test_level_balance_offset_is_reachable_at_neutral_height(scene):
    report = equilibrium.estimate_level_balance(scene)
    candidate = report["candidate"]
    assert candidate is not None, report
    assert abs(candidate["com_from_axle_m"]) < 1e-6


def test_equilibrium_cli_dry_run_and_write(scene, tmp_path, capsys):
    profile = tmp_path / "tuning.yaml"
    source = ("# test profile\nparameters:\n  balance_offset_m: 0.0  # keep comment\n"
              "  balance_pitch_rad: 0.0\n  cost.q.body_position: 150.0\n")
    profile.write_text(source)
    args = ["--scene", str(scene), "--profile", str(profile)]
    equilibrium.main(args)
    preview = json.loads(capsys.readouterr().out)["profile"]
    assert preview["previous_offset_m"] == 0.0
    assert preview["updated"] is False
    assert profile.read_text() == source

    equilibrium.main([*args, "--write"])
    report = json.loads(capsys.readouterr().out)["profile"]
    assert report["updated"] is True
    assert profile.read_text() == source.replace("0.0  # keep comment",
                                                f"{report['calculated_offset_m']}  # keep comment")
    assert -0.03 <= report["calculated_offset_m"] <= 0.03


@pytest.mark.parametrize("source", ["parameters: {}\n", "parameters:\n  balance_pitch_rad: 0.0\n"])
def test_equilibrium_inserts_missing_offset(source):
    old, updated = equilibrium.updated_profile(source, -1e-6)
    expected = yaml.safe_load(source)
    expected["parameters"]["balance_offset_m"] = -1e-6
    assert old is None
    assert yaml.safe_load(updated) == expected


@pytest.mark.parametrize("source, candidate", [("parameters: [\n", {"offset_m": 0.01}),
                                                ("parameters: {}\n", None)])
def test_equilibrium_does_not_write_on_failure(tmp_path, monkeypatch, source, candidate):
    profile = tmp_path / "tuning.yaml"
    profile.write_text(source)
    monkeypatch.setattr(equilibrium, "estimate_level_balance", lambda _: {"candidate": candidate})
    with pytest.raises(SystemExit) as result:
        equilibrium.main(["--scene", "example.xml", "--profile", str(profile), "--write"])
    assert result.value.code == 1
    assert profile.read_text() == source


def test_static_scene_owns_the_obstacle_course(scene, model):
    root = ET.parse(scene).getroot()
    assert root.find("include[@file='robot.xml']") is not None
    robot = ET.parse(scene.with_name("robot.xml")).getroot()
    assert robot.find("worldbody/geom") is None
    assert robot.find("worldbody/light") is None
    obstacles = {geom.get("name") for geom in root.findall("worldbody/geom")} - {"ground"}
    assert {"ramp_2cm_up", "ramp_5cm_up", "ramp_10cm_up", "threshold", "tile_6"} <= obstacles
    for name in obstacles:
        geom = model.geom(name)
        assert geom.pos[0] >= 2.0
        inner, outer = geom.pos[1] - geom.size[1], geom.pos[1] + geom.size[1]
        assert -0.1895 < inner <= 0.1825 <= outer
        assert geom.contype[0] == 1 and geom.conaffinity[0] == 2
