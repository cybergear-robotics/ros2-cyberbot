"""Native runtime and isolated DDS smoke tests. No physical robot endpoints are used.

Set CYBERBOT_SIMULATOR and CYBERBOT_RUNTIME_TEST to built executables when testing
before installation. The smoke test launches its own process in an isolated domain.
"""

import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import xml.etree.ElementTree as ET

import pytest
import yaml

from test_model import helper, xml  # noqa: F401: shared generator fixtures
from cyberbot_mujoco.model import ACTIVE_JOINTS, JOINT_NAMES, WHEEL_JOINTS


def executable(name, variable):
    configured = os.environ.get(variable)
    if configured:
        return configured
    from ament_index_python.packages import get_package_prefix
    try:
        path = Path(get_package_prefix("cyberbot_mujoco")) / "lib/cyberbot_mujoco" / name
    except LookupError:
        pytest.skip(f"Build cyberbot_mujoco or set {variable}")
    if not path.is_file():
        pytest.skip(f"Set {variable} to the built {name} executable")
    return str(path)


def hardware_description():
    root = ET.Element("robot", name="cyberbot_runtime_test")
    ET.SubElement(root, "link", name="base")
    for name in JOINT_NAMES:
        ET.SubElement(root, "link", name=name + "_link")
        joint = ET.SubElement(root, "joint", name=name, type="continuous")
        ET.SubElement(joint, "parent", link="base")
        ET.SubElement(joint, "child", link=name + "_link")
    control = ET.SubElement(root, "ros2_control", name="MujocoSystem", type="system")
    ET.SubElement(ET.SubElement(control, "hardware"), "plugin").text = "cyberbot_mujoco/MujocoSystem"
    for name in JOINT_NAMES:
        joint = ET.SubElement(control, "joint", name=name)
        for interface in ("position", "velocity", "effort"):
            ET.SubElement(joint, "state_interface", name=interface)
        if name in ACTIVE_JOINTS or name in WHEEL_JOINTS:
            ET.SubElement(joint, "command_interface", name="position" if name in ACTIVE_JOINTS else "effort")
    sensor = ET.SubElement(control, "sensor", name="imu")
    for interface in ("orientation.x", "orientation.y", "orientation.z", "orientation.w",
                      "angular_velocity.x", "angular_velocity.y", "angular_velocity.z",
                      "linear_acceleration.x", "linear_acceleration.y", "linear_acceleration.z"):
        ET.SubElement(sensor, "state_interface", name=interface)
    return ET.tostring(root, encoding="unicode")


@pytest.fixture
def model_path(tmp_path, xml):
    path = tmp_path / "model.xml"
    path.write_text(xml)
    return path


def test_native_runtime(model_path):
    program = executable("test_runtime", "CYBERBOT_RUNTIME_TEST")
    subprocess.run([program, str(model_path)], check=True, timeout=30)


def test_ros_pause_reset_and_broadcasters(model_path, tmp_path, monkeypatch):
    program = executable("simulator", "CYBERBOT_SIMULATOR")
    # Set the domain before initializing rclpy and before starting the child.
    monkeypatch.setenv("ROS_DOMAIN_ID", os.environ.get("CYBERBOT_TEST_DOMAIN", "182"))
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.delenv("DISPLAY", raising=False)
    monkeypatch.delenv("WAYLAND_DISPLAY", raising=False)
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu, JointState
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    from std_srvs.srv import Trigger
    from controller_manager_msgs.srv import ListControllers, SwitchController
    from rcl_interfaces.srv import GetParameters, SetParameters
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue

    params = tmp_path / "runtime.yaml"
    config = {
        "/sim/simulator": {"ros__parameters": {
            "model_path": str(model_path), "robot_description": hardware_description(),
            "headless": True, "realtime": True, "duration_s": 12.0}},
        "/sim/controller_manager": {"ros__parameters": {
            "update_rate": 225, "use_sim_time": True,
            "joint_state_broadcaster": {"type": "joint_state_broadcaster/JointStateBroadcaster", "params_file": [str(params)]},
            "imu_sensor_broadcaster": {"type": "imu_sensor_broadcaster/IMUSensorBroadcaster", "params_file": [str(params)]},
            "balance_controller": {"type": "cyberbot_balance/CyberbotController", "params_file": [str(params)]}}},
        "/sim/joint_state_broadcaster": {"ros__parameters": {"use_sim_time": True}},
        "/sim/imu_sensor_broadcaster": {"ros__parameters": {
            "use_sim_time": True, "sensor_name": "imu", "frame_id": "base"}},
        "/sim/balance_controller": {"ros__parameters": {"use_sim_time": True, "enabled": False}},
    }
    params.write_text(yaml.safe_dump(config))
    log_path = tmp_path / "simulator.log"
    with log_path.open("w") as log:
        process = subprocess.Popen([program, "--ros-args", "--params-file", str(params)],
                                   stdout=log, stderr=subprocess.STDOUT)
    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node("runtime_smoke", namespace="/sim/test", context=context)
    executor = rclpy.executors.SingleThreadedExecutor(context=context)
    executor.add_node(node)
    joints, imus, truths, clocks = [], [], [], []
    subscriptions = [
        node.create_subscription(JointState, "/sim/joint_states", joints.append, qos_profile_sensor_data),
        node.create_subscription(Imu, "/sim/imu_sensor_broadcaster/imu", imus.append, qos_profile_sensor_data),
        node.create_subscription(Odometry, "/sim/truth/odom", truths.append, qos_profile_sensor_data),
        node.create_subscription(Clock, "/clock", clocks.append, 10),
    ]

    def wait(predicate, timeout=8):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
            assert process.poll() is None, log_path.read_text()
            if predicate():
                return
        pytest.fail("Timed out waiting for simulator\n" + log_path.read_text())

    def call(service_type, name):
        client = node.create_client(service_type, name)
        assert client.wait_for_service(timeout_sec=5), log_path.read_text()
        future = client.call_async(service_type.Request())
        wait(future.done)
        response = future.result()
        node.destroy_client(client)
        return response

    try:
        wait(lambda: len(joints) > 5 and len(imus) > 5 and len(truths) > 5 and len(clocks) > 5)
        assert set(joints[-1].name) == set(JOINT_NAMES)
        assert len(joints[-1].position) == len(joints[-1].velocity) == len(joints[-1].effort) == 10
        q = imus[-1].orientation
        assert math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w) == pytest.approx(1, abs=1e-8)
        assert imus[-1].header.frame_id == "base"
        listed = call(ListControllers, "/sim/controller_manager/list_controllers")
        assert {c.name: c.state for c in listed.controller} == {
            "balance_controller": "active", "joint_state_broadcaster": "active",
            "imu_sensor_broadcaster": "active"}
        assert call(Trigger, "/sim/simulator/pause").success
        time.sleep(0.1)
        for _ in range(10):
            executor.spin_once(timeout_sec=0.01)
        paused_stamp = clocks[-1].clock
        count = len(truths)
        time.sleep(0.1)
        for _ in range(10):
            executor.spin_once(timeout_sec=0.01)
        assert clocks[-1].clock == paused_stamp
        assert len(truths) == count
        # Standard lifecycle services must work without advancing physical time.
        switcher = node.create_client(SwitchController, "/sim/controller_manager/switch_controller")
        assert switcher.wait_for_service(timeout_sec=3)
        for activate, deactivate in (([], ["balance_controller"]), (["balance_controller"], [])):
            request = SwitchController.Request()
            request.activate_controllers = activate
            request.deactivate_controllers = deactivate
            request.strictness = 2
            request.activate_asap = True
            request.timeout.sec = 3
            switched = switcher.call_async(request)
            wait(switched.done)
            assert switched.result().ok
        node.destroy_client(switcher)
        setter = node.create_client(SetParameters, "/sim/balance_controller/set_parameters")
        assert setter.wait_for_service(timeout_sec=3)
        enable = SetParameters.Request(parameters=[Parameter(name="enabled", value=ParameterValue(
            type=ParameterType.PARAMETER_BOOL, bool_value=True))])
        enabled = setter.call_async(enable)
        wait(enabled.done)
        assert enabled.result().results[0].successful
        node.destroy_client(setter)
        assert call(Trigger, "/sim/simulator/reset").success
        assert call(Trigger, "/sim/simulator/resume").success
        wait(lambda: len(truths) > count + 5)
        stamps = [c.clock.sec * 10**9 + c.clock.nanosec for c in clocks]
        assert stamps == sorted(stamps), "Reset rewound /clock"
        client = node.create_client(GetParameters, "/sim/balance_controller/get_parameters")
        assert client.wait_for_service(timeout_sec=3)
        request = GetParameters.Request(names=["enabled"])
        future = client.call_async(request)
        wait(future.done)
        assert not future.result().values[0].bool_value
        # The isolated graph must not contain physical MCU endpoints or root state services.
        assert all(name != "mcu" for name, _ in node.get_node_names_and_namespaces())
        services = dict(node.get_service_names_and_types())
        assert "/running" not in services and "/idle" not in services
    finally:
        process.send_signal(signal.SIGINT) if process.poll() is None else None
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        node.destroy_node()
        executor.shutdown()
        rclpy.shutdown(context=context)
    assert process.returncode == 0, log_path.read_text()


def test_bounded_headless_runtime(model_path, tmp_path):
    program = executable("simulator", "CYBERBOT_SIMULATOR")
    params = tmp_path / "bounded.yaml"
    metrics = tmp_path / "metrics.json"
    params.write_text(yaml.safe_dump({"/sim/simulator": {"ros__parameters": {
        "model_path": str(model_path), "robot_description": hardware_description(),
        "duration_s": 0.05, "realtime": False, "headless": True,
        "disturbance_start_s": 0.01, "disturbance_duration_s": 0.02,
        "disturbance_force_n": [10.0, 0.0, 0.0], "metrics_path": str(metrics),
        "controllers": ["joint_state_broadcaster"]}},
        "/sim/controller_manager": {"ros__parameters": {"update_rate": 225,
            "joint_state_broadcaster": {"type": "joint_state_broadcaster/JointStateBroadcaster"}}}}))
    env = dict(os.environ, ROS_DOMAIN_ID="183", ROS_LOCALHOST_ONLY="1")
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    result = subprocess.run([program, "--ros-args", "--params-file", str(params)], env=env,
                            capture_output=True, text=True, timeout=15)
    assert result.returncode == 0, result.stdout + result.stderr
    report = json.loads(metrics.read_text())
    assert report["disturbance_applied"] is True
    assert report["disturbance_impulse_ns"] == pytest.approx(0.2)
    assert report["path_length_m"] > 0
