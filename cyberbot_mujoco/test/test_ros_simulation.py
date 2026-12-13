"""Native runtime, DDS smoke, and behavior tests. No physical robot endpoints are used.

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

import pytest
import yaml

from ament_index_python.packages import get_package_share_directory

from cyberbot_mujoco.kinematics import JOINT_NAMES
from cyberbot_mujoco.prepare import prepare_simulation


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


def test_native_runtime(tmp_path):
    program = executable("test_runtime", "CYBERBOT_RUNTIME_TEST")
    params = prepare_simulation(tmp_path)
    simulator = yaml.safe_load(params.read_text())["/sim/simulator"]["ros__parameters"]
    urdf = Path(get_package_share_directory("cyberbot_description")) / "urdf/robot.urdf"
    subprocess.run([program, simulator["model_path"], str(urdf),
                    *[" ".join(map(str, simulator[name])) for name in ("initial_qpos", "initial_ctrl")]],
                   check=True, timeout=30)


def test_ros_pause_reset_and_broadcasters(tmp_path, monkeypatch):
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

    params = prepare_simulation(tmp_path, headless=True, duration_s=12.0)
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
        node.create_subscription(JointState, "/sim/joint_state", joints.append, qos_profile_sensor_data),
        node.create_subscription(Imu, "/sim/imu/data", imus.append, qos_profile_sensor_data),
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


def test_bounded_headless_runtime(tmp_path):
    program = executable("simulator", "CYBERBOT_SIMULATOR")
    metrics = tmp_path / "metrics.json"
    params = prepare_simulation(tmp_path, headless=True, realtime=False, duration_s=0.05,
                                disturbance_start_s=0.01, disturbance_duration_s=0.02,
                                disturbance_force_n=(10.0, 0.0, 0.0), metrics_path=metrics)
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


def test_stationary_measurement_window(tmp_path):
    program = executable("simulator", "CYBERBOT_SIMULATOR")
    metrics = tmp_path / "stationary.json"
    start, end = 1.0, 3.0
    params = prepare_simulation(tmp_path, headless=True, realtime=False, duration_s=end,
                                stationary_start_s=start, metrics_path=metrics)
    env = dict(os.environ, ROS_DOMAIN_ID="184", ROS_LOCALHOST_ONLY="1")
    for display in ("DISPLAY", "WAYLAND_DISPLAY"):
        env.pop(display, None)
    result = subprocess.run([program, "--ros-args", "--params-file", str(params)], env=env,
                            capture_output=True, text=True, timeout=15)
    assert result.returncode == 0, result.stdout + result.stderr
    report = json.loads(metrics.read_text())
    assert report["disturbance_applied"] is False
    assert report["controller_state"] == "running", report
    window = report["stationary"]
    assert start <= window["start_s"] <= start + 1 / 225
    assert end <= window["end_s"] <= end + 1 / 225
    assert window["samples"] == pytest.approx((end - start) * 225, abs=1)
    assert all(math.isfinite(value) for value in window.values())
    assert 0 <= window["maximum_drift_m"] <= report["path_length_m"]
    assert 0 <= window["final_speed_m_s"] <= window["maximum_speed_m_s"]
    for axis in ("pitch", "roll"):
        assert abs(window[f"mean_{axis}_rad"]) <= window[f"maximum_{axis}_rad"] + 1e-12
        assert window[f"{axis}_rate_rms_rad_s"] >= 0


STATIONARY_LIMITS = {
    "maximum_drift_m": 0.01,
    "maximum_speed_m_s": 0.02,
    "maximum_pitch_rad": math.radians(1),
    "maximum_roll_rad": math.radians(1),
    "pitch_rate_rms_rad_s": 0.02,
    "roll_rate_rms_rad_s": 0.08,
}


@pytest.mark.parametrize("start_at_offset, start, domain", [
    pytest.param(True, 1.0, "186", id="calibrated-pose"),
    pytest.param(False, 10.0, "187", id="unshifted-neutral-pose"),
])
def test_robot_stands_still(tmp_path, start_at_offset, start, domain):
    program = executable("simulator", "CYBERBOT_SIMULATOR")
    profile = Path(__file__).resolve().parents[1] / "config/tuning.yaml"
    metrics = tmp_path / "stationary.json"
    end = start + 5.0
    params = prepare_simulation(tmp_path, headless=True, realtime=False, duration_s=end,
                                stationary_start_s=start, metrics_path=metrics,
                                tuning_profile=profile, start_at_balance_offset=start_at_offset)
    env = dict(os.environ, ROS_DOMAIN_ID=domain, ROS_LOCALHOST_ONLY="1")
    for display in ("DISPLAY", "WAYLAND_DISPLAY"):
        env.pop(display, None)
    result = subprocess.run([program, "--ros-args", "--params-file", str(params)], env=env,
                            capture_output=True, text=True, timeout=30)
    assert result.returncode == 0 and metrics.is_file(), result.stdout + result.stderr

    report = json.loads(metrics.read_text())
    assert report["disturbance_applied"] is False, report
    assert (report["controller_state"], report["controller_reason"]) == ("running", "none"), report
    window = report["stationary"]
    epsilon = 1e-8  # Simulation-step time is represented as floating point.
    assert start - epsilon <= window["start_s"] <= start + 1 / 225 + epsilon, window
    assert end - epsilon <= window["end_s"] <= end + 1 / 225 + epsilon, window
    assert window["samples"] == pytest.approx((end - start) * 225, abs=1), window

    checks = [(key, window[key], limit) for key, limit in STATIONARY_LIMITS.items()]
    if not start_at_offset:
        # A longer warmup must not hide a large excursion or tilt during acquisition.
        checks.extend([
            ("full_run.maximum_displacement_m", report["maximum_displacement_m"], 0.10),
            ("full_run.maximum_pitch_rad", report["maximum_pitch_rad"], math.radians(5)),
            ("full_run.maximum_roll_rad", report["maximum_roll_rad"], math.radians(5)),
        ])
    failures = [f"{key}: measured {value:.6g}, limit {limit:.6g}"
                for key, value, limit in checks if not 0 <= value <= limit]
    assert not failures, "Stationary behavior limits exceeded:\n" + "\n".join(failures)
