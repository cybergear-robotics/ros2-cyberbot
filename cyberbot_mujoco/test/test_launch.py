"""Verify the installed launch path, not just direct native runtime construction."""

import json
import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import mujoco
import pytest
import yaml
from ament_index_python.packages import get_package_share_directory

from cyberbot_mujoco.prepare import prepare_simulation
from tuning.lqr import GAIN_NAMES
from tuning.tuning import load_profile


def test_prepared_interfaces_and_simulation_isolation(tmp_path):
    profile = tmp_path / "profile.yaml"
    profile.write_text("parameters:\n  balance_pitch_rad: -0.01217\n")
    metrics = tmp_path / "metrics.json"
    path = prepare_simulation(tmp_path, paused=True, tuning_profile=profile,
                              disturbance_start_s=1.0, disturbance_force_n=(20.0, 0.0, 0.0),
                              metrics_path=metrics, video_output=tmp_path / "run.mp4",
                              video_fps=30, video_width=640, video_height=480)
    config = yaml.safe_load(path.read_text())
    assert set(config) == {"/sim/simulator", "/sim/controller_manager",
                           "/sim/joint_state_broadcaster", "/sim/imu_sensor_broadcaster",
                           "/sim/balance_controller"}
    balance = config["/sim/balance_controller"]["ros__parameters"]
    assert balance["enabled"] is True
    assert balance["model_housing_compensation"] is True
    assert balance["balance_pitch_rad"] == pytest.approx(-0.01217)
    assert all(isinstance(balance[name], float) for name in GAIN_NAMES)
    simulator = config["/sim/simulator"]["ros__parameters"]
    balance = config["/sim/balance_controller"]["ros__parameters"]
    assert balance["height_limit_m"] == 0.05
    assert balance["height_rate_limit_mps"] == 0.07
    assert balance["terrain_roll_level_gain_mps_per_rad"] == 0.75
    assert simulator["paused"] is True
    assert simulator["headless"] is False
    assert simulator["disturbance_start_s"] == pytest.approx(1.0)
    assert simulator["disturbance_force_n"] == [20.0, 0.0, 0.0]
    assert simulator["metrics_path"] == str(metrics)
    assert simulator["video_output"] == str(tmp_path / "run.mp4")
    assert simulator["video_fps"] == pytest.approx(30)
    assert simulator["video_width"] == 640
    assert simulator["video_height"] == 480
    description = Path(get_package_share_directory("cyberbot_description"))
    assert Path(simulator["model_path"]) == description / "mjcf/scene.xml"
    assert not (tmp_path / "scene.xml").exists()
    assert not (tmp_path / "robot.xml").exists()
    mujoco_model = mujoco.MjModel.from_xml_path(simulator["model_path"])
    assert mujoco.mj_name2id(mujoco_model, mujoco.mjtObj.mjOBJ_BODY, "base") > 0
    assert mujoco.mj_name2id(mujoco_model, mujoco.mjtObj.mjOBJ_KEY, "neutral") == -1
    assert mujoco_model.njnt == 11
    assert mujoco_model.nu == 6
    qpos = simulator["initial_qpos"]
    ctrl = simulator["initial_ctrl"]
    data = mujoco.MjData(mujoco_model)
    data.qpos[:] = qpos
    mujoco.mj_kinematics(mujoco_model, data)
    for side in ("left", "right"):
        for suffix in ("", "_z"):
            first = data.site(f"closing_linkage_{side}_1{suffix}").xpos
            second = data.site(f"closing_linkage_{side}_2{suffix}").xpos
            assert first == pytest.approx(second, abs=1e-5)
        assert data.joint(f"wheel_{side}").xanchor[2] < data.joint(
            f"passive_{side}_front").xanchor[2]
    for actuator_name in ("joint_left_front", "joint_left_rear",
                          "joint_right_front", "joint_right_rear"):
        actuator = mujoco.mj_name2id(mujoco_model, mujoco.mjtObj.mjOBJ_ACTUATOR,
                                     actuator_name)
        joint = mujoco.mj_name2id(mujoco_model, mujoco.mjtObj.mjOBJ_JOINT,
                                  actuator_name)
        assert actuator >= 0 and joint >= 0
        qpos_address = mujoco_model.jnt_qposadr[joint]
        assert mujoco_model.qpos0[qpos_address] == 0.0
        assert not mujoco_model.jnt_limited[joint]
        assert abs(qpos[qpos_address]) > 0.3
        assert ctrl[actuator] == pytest.approx(qpos[qpos_address])
    root = ET.fromstring(simulator["robot_description"])
    assert simulator["robot_description"] == (description / "urdf/robot.urdf").read_text()
    control = root.find("ros2_control")
    assert len(control.findall("joint/command_interface")) == 6
    assert len(control.findall("joint/state_interface")) == 30
    assert len(control.findall("sensor/state_interface")) == 10
    assert {joint.get("name") for joint in root.findall("joint") if joint.get("type") != "fixed"} == {
        joint.get("name") for joint in control.findall("joint")}
    assert "/mcu" not in path.read_text()


def test_reject_hardware_namespace(tmp_path):
    with pytest.raises(ValueError, match="namespaces"):
        prepare_simulation(tmp_path, namespace="/mcu")


def test_profile_offset_sets_start_pose_and_controller_reference(tmp_path):
    profile = tmp_path / "offset.yaml"
    profile.write_text("parameters: {balance_pitch_rad: 0.0, balance_offset_m: -0.0088}\n")
    default_path = prepare_simulation(tmp_path / "default")
    path = prepare_simulation(tmp_path / "offset", tuning_profile=profile)
    config = yaml.safe_load(path.read_text())
    balance = config["/sim/balance_controller"]["ros__parameters"]
    assert balance["balance_offset_m"] == pytest.approx(-0.0088)
    assert balance["balance_pitch_rad"] == 0.0
    simulator = config["/sim/simulator"]["ros__parameters"]
    neutral = yaml.safe_load(default_path.read_text())["/sim/simulator"]["ros__parameters"]
    model = mujoco.MjModel.from_xml_path(simulator["model_path"])
    data = mujoco.MjData(model)
    data.qpos[:] = simulator["initial_qpos"]
    mujoco.mj_forward(model, data)
    assert data.xquat[model.body("base").id] == pytest.approx([1.0, 0.0, 0.0, 0.0])
    assert simulator["initial_ctrl"] != neutral["initial_ctrl"]
    with pytest.raises(ValueError, match="balance_offset_m"):
        load_profile(profile)


@pytest.mark.parametrize("value", [".nan", "true", "0.031"])
def test_reject_invalid_profile_offset(tmp_path, value):
    profile = tmp_path / "offset.yaml"
    profile.write_text(f"parameters: {{balance_offset_m: {value}}}\n")
    with pytest.raises(ValueError, match="within"):
        prepare_simulation(tmp_path, tuning_profile=profile)


def test_installed_launch_bounded_without_display(tmp_path):
    env = dict(os.environ, ROS_DOMAIN_ID="184", ROS_LOCALHOST_ONLY="1")
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    video = tmp_path / "headless.mp4"
    result = subprocess.run([
        "ros2", "launch", "cyberbot_mujoco", "mujoco.launch.py", "headless:=true",
        "realtime:=false", "duration_s:=0.1", f"video_output:={video}",
        "video_width:=320", "video_height:=240", "video_fps:=10"],
        env=env, capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, result.stdout + result.stderr
    assert "MuJoCo running: 225 Hz, 8 substeps, namespace /sim" in result.stdout
    assert "process has finished cleanly" in result.stdout
    assert video.stat().st_size > 100
    assert b"ftyp" in video.read_bytes()[:32]


def test_installed_launch_balances_from_neutral(tmp_path):
    env = dict(os.environ, ROS_DOMAIN_ID="185", ROS_LOCALHOST_ONLY="1")
    metrics_path = tmp_path / "balance.json"
    result = subprocess.run([
        "ros2", "launch", "cyberbot_mujoco", "mujoco.launch.py", "headless:=true",
        "realtime:=false", "duration_s:=10", f"metrics_path:={metrics_path}"],
        env=env, capture_output=True, text=True, timeout=30)
    assert result.returncode == 0 and metrics_path.is_file(), result.stdout + result.stderr
    metrics = json.loads(metrics_path.read_text())
    assert metrics["controller_state"] == "running", metrics
    assert metrics["controller_reason"] == "none", metrics
    assert metrics["maximum_pitch_rad"] < 0.1, metrics
    assert metrics["maximum_roll_rad"] < 0.1, metrics
