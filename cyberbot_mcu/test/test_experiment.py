"""CLI and passive capture tests; never contact a robot."""

import ast
import json
from pathlib import Path
import subprocess
import sys
import textwrap

import pytest
import yaml

from cyberbot_mcu import experiment


def test_state_changes_are_explicit_only():
    source = Path(experiment.__file__).read_text()
    tree = ast.parse(source)
    forbidden = {"set_parameters", "set_parameters_atomically", "create_publisher"}
    assert not any(isinstance(node, ast.Attribute) and node.attr in forbidden for node in ast.walk(tree))
    for function in tree.body:
        if isinstance(function, ast.FunctionDef) and function.name not in ("main", "_trigger"):
            assert not any(isinstance(node, ast.Name) and node.id == "_trigger" for node in ast.walk(function))
            assert not any(isinstance(node, ast.Attribute) and node.attr == "create_client"
                           for node in ast.walk(function))
    assert experiment.arguments(["running"]).command == "running"
    assert experiment.arguments(["idle"]).command == "idle"
    for command in ("start", "stop"):
        with pytest.raises(SystemExit):
            experiment.arguments([command])


@pytest.mark.parametrize("success", [True, False])
def test_explicit_service_response_is_checked(monkeypatch, success):
    from types import SimpleNamespace
    requests = []
    destroyed = []
    client = SimpleNamespace(wait_for_service=lambda **kwargs: True,
                             call_async=lambda request: requests.append(request))
    node = SimpleNamespace(create_client=lambda cls, name: client,
                           destroy_client=lambda c: destroyed.append(c))
    monkeypatch.setattr(experiment, "_wait", lambda *args: SimpleNamespace(success=success, message="test"))
    if success:
        experiment._trigger(node, "/idle")
    else:
        with pytest.raises(RuntimeError, match="rejected"):
            experiment._trigger(node, "/running")
    assert len(requests) == 1
    assert destroyed == [client]


@pytest.mark.parametrize("duration", ["0", "-1", "nan", "inf"])
def test_reject_invalid_duration(duration):
    with pytest.raises(SystemExit):
        experiment.arguments(["record", "--duration", duration])


def test_resolve_latest_and_previous(tmp_path):
    for name in ("20261101T000001Z", "20261101T000002Z"):
        path = tmp_path / name
        path.mkdir()
        (path / "run.json").write_text("{}")
    (tmp_path / "unrelated").mkdir()
    assert experiment.resolve_run("latest", tmp_path).name == "20261101T000002Z"
    assert experiment.resolve_run("previous", tmp_path).name == "20261101T000001Z"
    assert experiment.resolve_run("20261101T000001Z", tmp_path).is_dir()
    with pytest.raises(ValueError, match="no latest"):
        experiment.resolve_run("latest", tmp_path / "missing")


def test_report_match_requires_complete_mcu_snapshot(tmp_path):
    report = tmp_path / "gains.yaml"
    report.write_text(yaml.safe_dump({"gains": {"lqr.k.test": 2.0}, "balance_pitch_rad": 0.01,
                                      "sample_period_s": 1 / 225}))
    values = {"lqr.k.test": 2.0, "balance_pitch_rad": 0.01, "lqr.sample_period_s": 1 / 225}
    assert experiment._report_match(report, {"parameters": values})
    assert not experiment._report_match(report, {"error": "unavailable"})
    assert not experiment._report_match(report, {"parameters": {**values, "lqr.k.extra": 3.0}})
    assert not experiment._report_match(report, {"parameters": {**values, "lqr.k.test": 3.0}})


def test_offline_cli_analysis_and_comparison(tmp_path, capsys):
    paths = []
    for i in range(2):
        path = tmp_path / f"run{i}.jsonl"
        path.write_text(json.dumps({"receipt_s": 0, "topic": "_metadata",
                                    "message": {"mode": "passive"}}) + "\n")
        paths.append(path)
    experiment.main(["analyse", str(paths[0])])
    assert "RUNNING samples=0" in capsys.readouterr().out
    assert paths[0].with_suffix(".summary.json").exists()
    experiment.main(["compare", str(paths[1]), str(paths[0])])
    output = capsys.readouterr().out
    assert "current: flags=" in output
    assert "baseline: flags=" in output
    assert paths[1].with_suffix(".comparison.json").exists()


@pytest.mark.parametrize("versions", [(1,), (2,), (1, 2)])
def test_offline_digest_preserves_wheel_and_body_coordinates(tmp_path, capsys, versions):
    records = []
    for version in versions:
        for mode in range(3):
            sequence = len(records) + 1
            data = [0.0] * (40 if version == 1 else 44)
            data[:5] = [float(version), sequence * 0.01, float(sequence), 0.004, 0.006]
            data[5] = 0.2 if version == 1 else 0.0
            data[7] = 0.3 if version == 1 else 0.5
            if version == 2:
                data[40:] = [1.2, 0.6, 1.2, float(mode)]
                data[37] = 0.1
            records.append({"receipt_s": sequence * 0.01, "topic": "/control/telemetry",
                            "message": {"data": data, "layout": {"dim": [], "data_offset": 0}}})
    path = tmp_path / "telemetry.jsonl"
    path.write_text("\n".join(json.dumps(record) for record in records) + "\n")
    experiment.main(["analyse", str(path)])
    output = capsys.readouterr().out
    assert "forward_position_error_m" not in output
    assert "forward_velocity_error_mps" not in output
    for version, coordinate, position, velocity in [(1, "wheel", "0.2", "0.3"),
                                                    (2, "body", "0", "0.5")]:
        if version in versions:
            assert f"{coordinate}_position_error_m: mean={position} rms={position} max_abs={position}\n" in output
            assert f"{coordinate}_velocity_error_mps: mean={velocity} rms={velocity} max_abs={velocity}\n" in output
        else:
            assert f"{coordinate}_position_error_m" not in output
            assert f"{coordinate}_velocity_error_mps" not in output
    if 2 in versions:
        assert "body_reference_mode_samples: holding=1 driving=1 settling=1\n" in output
    else:
        assert "body_reference_mode_samples" not in output


def test_digest_shows_zero_mode_counts(capsys):
    experiment.print_digest({
        "source": "fixture", "data_quality": {"flags": []},
        "telemetry": {"running_samples": 1, "segment_count": 1, "observed_duration_s": 0},
        "metrics": {"body_reference_mode_samples": {"holding": 1, "driving": 0, "settling": 0}},
        "diagnostics": {"alert_count": 0},
    })
    assert "body_reference_mode_samples: holding=1 driving=0 settling=0\n" in capsys.readouterr().out


def test_snapshot_reads_all_gains_and_flags_missing_values(monkeypatch):
    from types import SimpleNamespace
    from cyberbot_mcu.lqr import GAIN_NAMES
    import rclpy.parameter_client
    captured = []

    class Client:
        def __init__(self, *args):
            pass

        def wait_for_services(self, **kwargs):
            return True

        def get_parameters(self, names):
            captured.extend(names)

    monkeypatch.setattr(rclpy.parameter_client, "AsyncParameterClient", Client)
    response = SimpleNamespace(values=[SimpleNamespace(type=3, double_value=0.1) for _ in range(50)])
    monkeypatch.setattr(experiment, "_wait", lambda *args: response)
    snapshot = experiment._snapshot(None, "/mcu")
    assert set(captured) == {*GAIN_NAMES, "balance_pitch_rad", "lqr.sample_period_s"}
    assert len(snapshot["parameters"]) == 50
    response.values[0].type = 0
    assert "missing/nonfinite" in experiment._snapshot(None, "/mcu")["error"]


@pytest.mark.parametrize("finish", ["complete", "interrupted", "failed"])
def test_real_passive_bag_roundtrip(tmp_path, finish):
    """Real DDS publisher + writer + offline reader, isolated from robot domains."""
    import os
    pytest.importorskip("rosbag2_py")
    code = textwrap.dedent('''
        import json
        import sys
        from pathlib import Path
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import Float64MultiArray
        from cyberbot_mcu import experiment
        from cyberbot_mcu.experiment_analysis import analyse

        rclpy.init(args=[])
        node = rclpy.create_node("isolated_passive_capture_test")
        publisher = node.create_publisher(Float64MultiArray, "/control/telemetry", qos_profile_sensor_data)
        sequence = [0]
        def publish():
            sequence[0] += 1
            if sequence[0] == 30 and sys.argv[2] == "interrupted":
                raise KeyboardInterrupt
            if sequence[0] == 30 and sys.argv[2] == "failed":
                raise RuntimeError("injected recording error")
            data = [0.0] * 40
            data[0:4] = [1.0, sequence[0] * 0.02, float(sequence[0]), 1/225]
            data[6] = 0.03
            publisher.publish(Float64MultiArray(data=data))
        timer = node.create_timer(0.02, publish)
        experiment._snapshot = lambda *args: {"error": "deliberately no MCU in isolated test"}
        args = experiment.arguments(["--root", sys.argv[1], "record", "--duration", "1.5", "--no-analysis"])
        try:
            try:
                run = experiment.record(node, args)
            except RuntimeError as error:
                assert sys.argv[2] == "failed" and str(error) == "injected recording error"
                run = next(Path(sys.argv[1]).iterdir())
            report = analyse(run)
            assert report["telemetry"]["running_samples"] > 5, report
            assert abs(report["metrics"]["pitch_error_rad"]["rms"] - 0.03) < 1e-9
            metadata = json.loads((run / "run.json").read_text())
            assert metadata["status"] == sys.argv[2], metadata
            assert metadata["topic_counts"]["/control/telemetry"] > 5
            assert metadata.get("mcu_parameters_unchanged") is None
        finally:
            node.destroy_node()
            rclpy.shutdown()
    ''')
    env = {**os.environ, "ROS_DOMAIN_ID": "173", "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
           "ROS_LOCALHOST_ONLY": "1"}
    result = subprocess.run([sys.executable, "-c", code, str(tmp_path), finish], env=env,
                            capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, result.stdout + result.stderr
