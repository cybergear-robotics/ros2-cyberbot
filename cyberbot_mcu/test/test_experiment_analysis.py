"""Pure Python fixtures: no ROS installation or running robot required."""

import builtins
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from cyberbot_mcu.experiment_analysis import (  # noqa: E402
    analyse, compare_reports, format_summary, write_analysis,
)


def telemetry(t, sequence=1, version=1, mode=0):
    # Literal firmware indices deliberately independent of the implementation map.
    a = [0.0] * 40
    a[0:5] = [1.0, t, float(sequence), 0.004, 0.006]
    a[5:17] = [0.2, 0.1, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0, 1.1, 1.2]
    a[17:25] = [2.0, 3.0, 0.04, 0.05, 1.0, 3.0, 0.02, 0.05]
    a[25:29] = [0.03, 0.04, 0.01, 0.01]
    a[33:40] = [0.11, -0.12, 2.0, -3.0, 0.0, 0.0, 0.008]
    if version == 2:
        a[0] = 2.0
        a[5] = 0.2 if mode == 0 else 0.0
        a[37] = 0.1
        a += [1.2, 0.4, 1.0, float(mode)]
    return {"data": a, "layout": {"dim": [], "data_offset": 0}}


def row(t, message, topic="/control/telemetry"):
    return {"receipt_s": t, "topic": topic, "message": message}


def diagnostic(state=None, level="\x00", name="state", message="healthy"):
    return {"status": [{"hardware_id": "mcu", "name": name, "level": level,
                        "message": message,
                        "values": [{"key": "state", "value": state}] if state else []}]}


def recording(tmp_path, rows):
    path = tmp_path / "passive.jsonl"
    path.write_text("\n".join(json.dumps(r) for r in rows) + "\n", encoding="utf-8")
    return path


@pytest.mark.parametrize("version", [1, 2])
def test_known_firmware_mapping_and_lazy_ros(tmp_path, monkeypatch, version):
    original_import = builtins.__import__

    def no_ros(name, *args, **kwargs):
        assert not name.startswith(("rclpy", "rosbag2_py", "rosidl_runtime_py"))
        return original_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", no_ros)
    path = recording(tmp_path, [row(t, telemetry(t, i + 1, version)) for i, t in enumerate([1, 1.1, 1.2])])
    report = analyse(path)
    metrics = report["metrics"]
    for name, expected in [("pitch_error_rad", 0.1), ("roll_error_rad", 0.9),
                           ("yaw_error_rad", 0.7),
                           ("dt_s", 0.004), ("feedback_age_s", 0.006),
                           ("sample_age_s", 0.008), ("left_torque_nm", 0.11),
                           ("right_torque_nm", -0.12), ("offset_tracking_error_m", 0.02),
                           ("height_tracking_error_m", 0.03)]:
        assert metrics[name]["mean"] == pytest.approx(expected)
    coordinate = "wheel" if version == 1 else "body"
    assert metrics[f"{coordinate}_position_error_m"]["mean"] == pytest.approx(0.2)
    assert metrics[f"{coordinate}_velocity_error_mps"]["mean"] == pytest.approx(0.3)
    assert "forward_position_error_m" not in metrics
    other = "body" if version == 1 else "wheel"
    assert f"{other}_position_error_m" not in metrics
    assert report["telemetry"]["supported_versions"] == [1, 2]
    assert report["telemetry"]["version_samples"][str(version)] == 3
    if version == 2:
        for name, expected in [("body_position_m", 1.2), ("body_velocity_mps", 0.4),
                               ("body_target_position_m", 1.0)]:
            assert metrics[name]["mean"] == pytest.approx(expected)
            assert name in format_summary(report)
        assert metrics["body_reference_mode_samples"] == {"holding": 3, "driving": 0, "settling": 0}
        assert "body_reference_mode_samples" in format_summary(report)
    assert metrics["torque_mean_nm_limiting"]["fraction"] == 1
    assert metrics["torque_differential_nm_limiting"]["fraction"] == 0
    assert metrics["offset_rate_mps_limiting"]["fraction"] == 1
    assert metrics["height_rate_mps_limiting"]["fraction"] == 0
    assert metrics["left_wheel_travel_rad"] == pytest.approx(0.4)
    assert metrics["right_wheel_travel_rad"] == pytest.approx(0.6)
    assert report["telemetry"]["segment_count"] == 1
    assert report["data_quality"]["topics"]["/control/telemetry"]["median_rate_hz"] == pytest.approx(10)
    assert "missing_state_timeline" in report["data_quality"]["flags"]
    json.dumps(report, allow_nan=False)


def test_mixed_versions_keep_error_coordinates_and_segments_separate(tmp_path):
    rows = [row(1, telemetry(1)), row(1.01, telemetry(1.01, 2)),
            row(1.02, telemetry(1.02, 3, 2, mode=1)),
            row(1.03, telemetry(1.03, 4, 2, mode=2))]
    report = analyse(recording(tmp_path, rows))
    metrics = report["metrics"]
    assert report["telemetry"]["version_samples"] == {"1": 2, "2": 2}
    assert report["telemetry"]["segment_count"] == 2
    assert metrics["left_wheel_travel_rad"] == pytest.approx(0.04)
    assert metrics["wheel_position_error_m"]["mean"] == pytest.approx(0.2)
    assert metrics["body_position_error_m"]["abs_max"] == 0
    assert metrics["body_velocity_error_mps"]["mean"] == pytest.approx(0.4 - 0.1)
    assert metrics["body_reference_mode_samples"] == {"holding": 0, "driving": 1, "settling": 1}
    json.dumps(report, allow_nan=False)


@pytest.mark.parametrize("version,size", [(1, 39), (1, 44), (2, 40), (2, 43), (2, 45), (3, 44), (True, 40)])
def test_schema_version_and_exact_size_required(tmp_path, version, size):
    sample = telemetry(1)
    sample["data"] = (sample["data"] + [0.0] * size)[:size]
    sample["data"][0] = version
    report = analyse(recording(tmp_path, [row(1, sample)]))
    assert report["telemetry"]["running_samples"] == 0
    assert report["data_quality"]["unsupported_schema_samples"] == 1


@pytest.mark.parametrize("mode", [-1, 3, 0.5, True, float("nan")])
def test_invalid_body_reference_mode_excluded(tmp_path, mode):
    sample = telemetry(1, version=2)
    sample["data"][43] = mode
    report = analyse(recording(tmp_path, [row(1, sample)]))
    assert report["telemetry"]["running_samples"] == 0
    assert report["data_quality"]["topics"]["/control/telemetry"]["invalid_samples"] == 1


def test_comparison_does_not_equate_wheel_and_body_errors(tmp_path):
    baseline = analyse(recording(tmp_path, [row(1, telemetry(1))]))
    current = analyse(recording(tmp_path, [row(1, telemetry(1, version=2))]))
    comparison = compare_reports(current, baseline)
    assert comparison["metrics"]["body_position_error_m.mean"]["delta"] is None
    assert comparison["metrics"]["wheel_position_error_m.mean"]["delta"] is None


def test_gaps_split_and_no_integration_or_spectrum_across_gaps(tmp_path):
    times = [1, 1.01, 1.02, 10, 10.01, 10.02]
    report = analyse(recording(tmp_path, [row(t, telemetry(t, i + 1)) for i, t in enumerate(times)]))
    assert report["telemetry"]["segment_count"] == 2
    assert report["telemetry"]["gap_threshold_s"] == 0.25
    assert report["telemetry"]["observed_duration_s"] == pytest.approx(0.04)
    assert report["metrics"]["left_wheel_travel_rad"] == pytest.approx(0.08)
    assert report["oscillation"]["status"] == "insufficient_contiguous_data"
    assert report["data_quality"]["topics"]["/control/telemetry"]["max_gap_s"] == pytest.approx(8.98)
    assert "telemetry_discontinuities" in report["data_quality"]["flags"]


def test_unknown_nonfinite_and_malformed_samples(tmp_path):
    unsupported = telemetry(1)
    unsupported["data"][0] = 2
    nonfinite = telemetry(1.2, 3)
    nonfinite["data"][6] = float("nan")
    bad_layout = telemetry(1.3, 4)
    bad_layout["layout"]["data_offset"] = 1
    path = recording(tmp_path, [row(1, unsupported), row(1.1, telemetry(1.1, 2)),
                                row(1.2, nonfinite), row(1.3, bad_layout),
                                row(1.4, telemetry(1.4, 5)), None,
                                {"receipt_s": float("inf"), "topic": "/odom"}])
    report = analyse(path)
    assert report["telemetry"]["running_samples"] == 2
    assert report["telemetry"]["segment_count"] == 2
    assert report["data_quality"]["unsupported_schema_samples"] == 2
    assert report["data_quality"]["invalid_records"] == 2
    assert report["data_quality"]["topics"]["/control/telemetry"]["invalid_samples"] == 3
    json.dumps(report, allow_nan=False)


def test_diagnostic_char_levels_running_selection_and_deduplication(tmp_path):
    rows = [row(0, diagnostic("STATE_IDLE"), "/diagnostics"), row(0.1, telemetry(0.1)),
            row(1, diagnostic("STATE_RUNNING"), "/diagnostics"), row(1.1, telemetry(1.1, 2)),
            row(1.2, diagnostic(level="\x01", name="battery", message="low"), "/diagnostics"),
            row(1.3, diagnostic(level="1", name="battery", message="low"), "/diagnostics"),
            row(1.4, diagnostic(level=2, name="joint/ID-1", message="stale"), "/diagnostics"),
            row(2, diagnostic("STATE_IDLE"), "/diagnostics"), row(2.1, telemetry(2.1, 3))]
    report = analyse(recording(tmp_path, rows))
    assert report["telemetry"]["running_samples"] == 1
    assert report["telemetry"]["excluded_by_state"] == 2
    assert report["diagnostics"]["alert_count"] == 3
    assert len(report["diagnostics"]["alerts"]) == 2
    assert report["diagnostics"]["alerts"][0]["count"] == 2
    assert [s["state"] for s in report["diagnostics"]["state_transitions"]] == ["IDLE", "RUNNING", "IDLE"]


def test_no_running_does_not_produce_primary_metrics(tmp_path):
    report = analyse(recording(tmp_path, [row(0, diagnostic("STATE_IDLE"), "/diagnostics"),
                                         row(0.1, telemetry(0.1))]))
    assert not report["metrics"]
    assert "no_running_state" in report["data_quality"]["flags"]
    assert "inadequate_telemetry_samples" in report["data_quality"]["flags"]


def test_alerts_and_transitions_are_capped(tmp_path):
    rows = [row(i, diagnostic("STATE_RUNNING" if i % 2 else "STATE_IDLE",
                              level="\x02", message=f"fault {i}"), "/diagnostics") for i in range(100)]
    report = analyse(recording(tmp_path, rows))
    assert report["diagnostics"]["alert_count"] == 100
    assert len(report["diagnostics"]["alerts"]) == 20
    assert report["diagnostics"]["alerts_omitted_count"] == 80
    assert report["diagnostics"]["state_transition_count"] == 100
    assert len(report["diagnostics"]["state_transitions"]) == 20


def test_joint_nan_fields_and_odometry_gaps(tmp_path):
    def odom(x):
        return {"pose": {"pose": {"position": {"x": x, "y": 0}}},
                "twist": {"twist": {"linear": {"x": 0.2}}}}

    rows = [row(0, diagnostic("STATE_RUNNING"), "/diagnostics")]
    rows += [row(t, odom(x), "/odom") for t, x in [(0, 0), (0.1, 0.1), (0.2, 0.2), (10, 100)]]
    rows += [row(0.1, {"name": ["wheel", "passive"], "effort": [0.4, float("nan")],
                       "position": [], "velocity": []}, "/joint_state")]
    report = analyse(recording(tmp_path, rows))
    assert report["metrics"]["odom_path_length_m"] == pytest.approx(0.2)
    assert report["metrics"]["odom_segment_displacement_max_m"] == pytest.approx(0.2)
    assert report["joint_reported_effort"]["wheel"]["rms"] == pytest.approx(0.4)
    assert report["data_quality"]["invalid_joint_fields"] == 1
    assert "/joint_states" not in report["data_quality"]["missing_topics"]


@pytest.mark.parametrize("version", [1, 2])
def test_observational_oscillation_requires_long_contiguous_segment(tmp_path, version):
    rows = []
    for i, t in enumerate(np.linspace(1, 7, 601)):
        sample = telemetry(float(t), i + 1, version)
        sample["data"][6] = 0.01 * np.sin(2 * np.pi * 2 * t) + 0.002 * t
        rows.append(row(float(t), sample))
    report = analyse(recording(tmp_path, rows))
    assert report["oscillation"]["observational"] is True
    assert report["oscillation"]["peak_hz"] == pytest.approx(2, abs=0.2)
    assert report["oscillation"]["duration_s"] == pytest.approx(6)


def test_comparison_numeric_only_missing_and_zero_baseline():
    report = {"metrics": {"pitch": {"rms": 0.2}, "travel": 2, "label": "x", "flag": True}}
    baseline = {"metrics": {"pitch": {"rms": 0.1}, "travel": 0, "old": 4}}
    result = compare_reports(report, baseline)
    assert result["metrics"]["pitch.rms"] == {"value": 0.2, "baseline": 0.1, "delta": 0.1}
    assert result["metrics"]["travel"]["delta"] == 2
    assert result["metrics"]["old"]["delta"] is None
    assert "label" not in result["metrics"] and "flag" not in result["metrics"]
    assert "score" not in result


def test_write_analysis_jsonl_and_format(tmp_path):
    path = recording(tmp_path, [row(1, telemetry(1)), row(1.1, telemetry(1.1, 2))])
    report = write_analysis(path)
    assert json.loads(path.with_suffix(".summary.json").read_text()) == report
    markdown = path.with_suffix(".summary.md").read_text()
    assert markdown == format_summary(report)
    assert "no stability verdict" in markdown
    assert "pitch_error_rad" in markdown
    assert "Topic Quality" in markdown


def test_write_run_directory_metadata_without_ros(tmp_path, monkeypatch):
    import cyberbot_mcu.experiment_analysis as module

    (tmp_path / "bag").mkdir()
    (tmp_path / "run.json").write_text(json.dumps({"mode": "passive", "gains": list(range(48))}))
    monkeypatch.setattr(module, "_records", lambda path: iter([row(1, telemetry(1))]))
    report = write_analysis(tmp_path)
    assert report["metadata"] == {"mode": "passive"}
    assert (tmp_path / "summary.json").exists()
    assert (tmp_path / "summary.md").exists()


@pytest.mark.parametrize("kind", ["clock_reset", "duplicate_sequence", "reordered_receipt"])
def test_telemetry_discontinuities(tmp_path, kind):
    second = telemetry(1.01, 2)
    receipt = 1.01
    if kind == "clock_reset":
        second["data"][1] = 0.01
    elif kind == "duplicate_sequence":
        second["data"][2] = 1
    else:
        receipt = 0.99
    report = analyse(recording(tmp_path, [row(1, telemetry(1)), row(receipt, second)]))
    assert report["telemetry"]["segment_count"] == 2
    assert report["metrics"]["left_wheel_travel_rad"] == 0


def test_empty_and_malformed_jsonl(tmp_path):
    path = tmp_path / "empty.jsonl"
    path.write_text("not json\n\n{}\n")
    report = analyse(path)
    assert report["data_quality"]["invalid_records"] == 2
    assert report["metrics"] == {}
    assert "no_running_evidence" in report["data_quality"]["flags"]
    json.dumps(report, allow_nan=False)


def test_running_transition_splits_even_short_telemetry_gap(tmp_path):
    rows = [row(0, diagnostic("STATE_RUNNING"), "/diagnostics"),
            row(1, telemetry(1)),
            row(1.01, diagnostic("STATE_IDLE"), "/diagnostics"),
            row(1.02, diagnostic("STATE_RUNNING"), "/diagnostics"),
            row(1.03, telemetry(1.03, 2))]
    report = analyse(recording(tmp_path, rows))
    assert report["telemetry"]["segment_count"] == 2
    assert report["metrics"]["left_wheel_travel_rad"] == 0


def test_sequence_wrap_is_not_a_reset(tmp_path):
    rows = [row(1, telemetry(1, 2**32 - 1)), row(1.01, telemetry(1.01, 0))]
    report = analyse(recording(tmp_path, rows))
    assert report["telemetry"]["segment_count"] == 1


def test_bag_reader_resolves_run_bag_and_counts_bad_samples(tmp_path, monkeypatch):
    import cyberbot_mcu.experiment_analysis as module

    (tmp_path / "bag").mkdir()
    opened = []
    decoded = []
    rows = iter([("/control/telemetry", b"good", 1_000_000_000),
                 ("/control/telemetry", b"bad", 1_010_000_000),
                 ("/unrelated", b"unused", 1_020_000_000)])
    pending = []

    class Reader:
        def open(self, storage, converter):
            opened.append(storage.uri)

        def get_all_topics_and_types(self):
            return [SimpleNamespace(name="/control/telemetry", type="std_msgs/msg/Float64MultiArray")]

        def has_next(self):
            try:
                pending.append(next(rows))
                return True
            except StopIteration:
                return False

        def read_next(self):
            return pending.pop()

    def deserialize(data, cls):
        decoded.append(data)
        if data == b"bad":
            raise ValueError("bad CDR")
        return telemetry(1)

    fake_ros = {
        "rosbag2_py": SimpleNamespace(SequentialReader=Reader, StorageOptions=SimpleNamespace,
                                      ConverterOptions=lambda *args: args),
        "rclpy.serialization": SimpleNamespace(deserialize_message=deserialize),
        "rosidl_runtime_py.convert": SimpleNamespace(message_to_ordereddict=lambda msg: msg),
        "rosidl_runtime_py.utilities": SimpleNamespace(get_message=lambda name: object),
    }
    original_import = builtins.__import__

    def import_ros(name, *args, **kwargs):
        return fake_ros[name] if name in fake_ros else original_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", import_ros)
    report = module.analyse(tmp_path)
    assert opened == [str(tmp_path / "bag")]
    assert decoded == [b"good", b"bad"]
    assert report["telemetry"]["running_samples"] == 1
    assert report["data_quality"]["topics"]["/control/telemetry"]["invalid_samples"] == 1
    assert report["data_quality"]["topics"]["/unrelated"]["count"] == 1


def test_bag_without_ros_has_actionable_error(tmp_path, monkeypatch):
    original_import = builtins.__import__

    def no_ros(name, *args, **kwargs):
        if name == "rosbag2_py":
            raise ImportError("not installed")
        return original_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", no_ros)
    with pytest.raises(RuntimeError, match="sourced ROS 2 environment"):
        analyse(tmp_path)


def test_metadata_snapshots_and_failed_status(tmp_path, monkeypatch):
    import cyberbot_mcu.experiment_analysis as module

    (tmp_path / "bag").mkdir()
    metadata = {"status": "failed", "mcu_parameters_unchanged": False,
                "report_matches_mcu_before": False,
                "mcu_before": {"parameters": {"gain": 1.0}},
                "mcu_after": {"parameters": {"gain": 2.0}}}
    (tmp_path / "run.json").write_text(json.dumps(metadata))
    monkeypatch.setattr(module, "_records", lambda path: iter([row(1, telemetry(1))]))
    report = analyse(tmp_path)
    assert {"mcu_parameters_changed", "run_failed", "report_mismatch_mcu_before"} <= set(report["data_quality"]["flags"])
    provenance = report["parameter_provenance"]
    assert provenance["before_sha256"] != provenance["after_sha256"]
    assert provenance["mcu_parameters_unchanged"] is False
    assert provenance["report_matches_mcu_before"] is False
    assert "mcu_before" not in report["metadata"]
    assert "missing_parameter_snapshots" not in report["data_quality"]["flags"]


@pytest.mark.parametrize("snapshot", [None, {}, {"error": "timeout"},
                                      {"parameters": {}}, {"parameters": {"gain": float("nan")}},
                                      {"parameters": {"gain": True}}])
def test_missing_or_invalid_snapshots_are_not_unchanged(tmp_path, snapshot):
    metadata = {"status": "interrupted", "mcu_before": snapshot,
                "mcu_after": {"parameters": {"gain": 1.0}}, "mcu_parameters_unchanged": None}
    report = analyse(recording(tmp_path, [row(0, metadata, "_metadata")]))
    assert "missing_parameter_snapshots" in report["data_quality"]["flags"]
    assert "run_interrupted" in report["data_quality"]["flags"]
    assert report["parameter_provenance"]["before_sha256"] is None
    assert report["parameter_provenance"]["mcu_parameters_unchanged"] is None


def test_snapshot_equality_ignores_order_and_detects_unreported_change(tmp_path):
    metadata = {"mcu_before": {"parameters": {"gain": 1, "trim": 0}},
                "mcu_after": {"parameters": {"trim": 0.0, "gain": 1.0}}}
    report = analyse(recording(tmp_path, [row(0, metadata, "_metadata")]))
    assert report["parameter_provenance"]["mcu_parameters_unchanged"] is True
    assert "missing_parameter_snapshots" not in report["data_quality"]["flags"]
    metadata["mcu_after"]["parameters"]["gain"] = 2
    report = analyse(recording(tmp_path, [row(0, metadata, "_metadata")]))
    assert report["parameter_provenance"]["mcu_parameters_unchanged"] is False
    assert "mcu_parameters_changed" in report["data_quality"]["flags"]


def test_failed_run_without_bag_and_nonfinite_metadata(tmp_path):
    (tmp_path / "run.json").write_text(json.dumps({"status": "failed", "recorded_duration_s": float("nan")}))
    report = write_analysis(tmp_path)
    assert {"missing_bag", "run_failed", "invalid_run_metadata", "missing_parameter_snapshots"} <= set(report["data_quality"]["flags"])
    assert "recorded_duration_s" not in report["metadata"]
    json.dumps(report, allow_nan=False)


def numeric_diagnostic(name, values, level=0, hardware_id="mcu"):
    return {"status": [{"name": name, "level": level, "hardware_id": hardware_id,
                        "message": "window", "values": [{"key": k, "value": v} for k, v in values.items()]}]}


def test_numeric_diagnostics_preserve_window_peaks_and_separate_alerts(tmp_path):
    rows = [row(0, diagnostic("STATE_IDLE"), "/diagnostics")]
    for i, level in enumerate([0, "\x01", 2]):
        rows += [row(i, numeric_diagnostic("control/linkage_height", {
            "saturation_fraction": str(i / 2), "feedback_age_ms_max": str(i * 10),
            "position_m": str(-0.01 * (i + 1)), "description": "not numeric",
            "invalid_peak": "NaN", "invalid_age": "inf"}, level), "/diagnostics")]
        rows += [row(i, numeric_diagnostic("performance/locomotion", {
            "rate_hz": str(225 - i * 10), "execution_us_max": str(1000 + i * 500)}), "/diagnostics")]
        rows += [row(i, numeric_diagnostic("transport/can", {"tx_queue_high_watermark": str(i * 5)}), "/diagnostics")]
        rows += [row(i, numeric_diagnostic("battery", {"voltage": str(24 - i), "overcurrent_alarm": str(i > 0)}), "/diagnostics")]
    rows += [row(3, numeric_diagnostic("performance/locomotion", {"rate_hz": "9999"}, hardware_id="other"), "/diagnostics")]
    rows += [row(3, numeric_diagnostic("unrelated", {"rate_hz": "9999"}), "/diagnostics")]
    report = analyse(recording(tmp_path, rows))
    aggregates = report["diagnostics"]["numeric_aggregates"]
    assert report["diagnostics"]["numeric_scope"] == "whole_recording"
    assert aggregates["control/linkage_height"]["saturation_fraction"] == {
        "count": 3, "mean": 0.5, "min": 0.0, "max": 1.0}
    assert aggregates["control/linkage_height"]["feedback_age_ms_max"]["max"] == 20
    assert aggregates["control/linkage_height"]["position_m"]["max"] == -0.01
    assert aggregates["performance/locomotion"]["rate_hz"]["min"] == 205
    assert aggregates["performance/locomotion"]["execution_us_max"]["max"] == 2000
    assert aggregates["transport/can"]["tx_queue_high_watermark"]["max"] == 10
    assert aggregates["battery"]["voltage"]["min"] == 22
    assert "overcurrent_alarm" not in aggregates["battery"]  # Text booleans are not guessed.
    assert "unrelated" not in aggregates
    assert "description" not in aggregates["control/linkage_height"]
    assert "invalid_peak" not in aggregates["control/linkage_height"]
    assert report["diagnostics"]["nonfinite_numeric_values"] == 6
    assert report["diagnostics"]["alert_count"] == 2
    markdown = format_summary(report)
    assert "Status / Field | Count | Mean | Min | Max" in markdown
    assert "control/linkage_height / saturation_fraction | 3 | 0.5 | 0 | 1" in markdown
    assert "Whole-recording numeric diagnostics" in markdown
    json.dumps(report, allow_nan=False)


def test_numeric_diagnostics_size_caps_keep_counting_existing_fields(tmp_path):
    rows = [row(0, numeric_diagnostic("performance/imu", {f"field_{i}": str(i) for i in range(200)}), "/diagnostics"),
            row(1, numeric_diagnostic("performance/imu", {"field_0": "999", "field_199": "999"}), "/diagnostics")]
    report = analyse(recording(tmp_path, rows))
    fields = report["diagnostics"]["numeric_aggregates"]["performance/imu"]
    assert len(fields) == 96
    assert fields["field_0"]["count"] == 2
    assert fields["field_0"]["max"] == 999
    assert report["diagnostics"]["numeric_values_omitted_count"] == 105
    assert "diagnostic_numeric_aggregates_truncated" in report["data_quality"]["flags"]


def test_malformed_diagnostic_values_do_not_hide_warn_and_fractional_levels_invalid(tmp_path):
    message = numeric_diagnostic("battery", {"voltage": "22"}, level=1)
    message["status"][0]["values"] = [None]
    rows = [row(0, message, "/diagnostics"),
            row(1, numeric_diagnostic("battery", {"voltage": "23"}, level=1.5), "/diagnostics")]
    report = analyse(recording(tmp_path, rows))
    assert report["diagnostics"]["alert_count"] == 1
    assert report["data_quality"]["topics"]["/diagnostics"]["invalid_samples"] == 2
    assert not report["diagnostics"]["numeric_aggregates"]


def test_comparison_quality_durations_parameters_and_conditions(tmp_path):
    before = {"gain": 1.0}
    metadata = {"mcu_before": {"parameters": before}, "mcu_after": {"parameters": before},
                "recorded_duration_s": 2.0, "note": "secured fixture A", "mode": "passive"}
    rows = [row(0, metadata, "_metadata"), row(1, telemetry(1)), row(1.1, telemetry(1.1, 2))]
    baseline = analyse(recording(tmp_path, rows))
    metadata = {**metadata, "mcu_before": {"parameters": {"gain": 2.0}}, "recorded_duration_s": 3.0,
                "note": "secured fixture B", "report_matches_mcu_before": False}
    current = analyse(recording(tmp_path, [row(0, metadata, "_metadata"), *rows[1:]]))
    comparison = compare_reports(current, baseline)
    assert comparison["parameters_match_before"] is False
    assert comparison["differing_metadata_conditions"] == ["note"]
    assert comparison["quality"]["current"]["recorded_duration_s"] == 3
    assert comparison["quality"]["baseline"]["recorded_duration_s"] == 2
    assert comparison["quality"]["current"]["observed_duration_s"] == pytest.approx(0.1)
    assert "report_mismatch_mcu_before" in comparison["quality"]["current"]["flags"]
    assert "report_mismatch_mcu_before" not in comparison["quality"]["baseline"]["flags"]
    assert "physical conditions" in comparison["note"]
    assert compare_reports(baseline, baseline)["parameters_match_before"] is True
    assert compare_reports({}, baseline)["parameters_match_before"] is None
    json.dumps(comparison, allow_nan=False)


def test_revision_provenance_survives_analysis_and_comparison(tmp_path):
    metadata = {"ros_source": {"head": "a" * 40, "tracked_changes": False},
                "firmware_source": {"head": "b" * 40, "tracked_changes": True},
                "arbitrary_nested": {"do_not_copy": "large"}}
    baseline = analyse(recording(tmp_path, [row(0, metadata, "_metadata")]))
    metadata["ros_source"]["head"] = "c" * 40
    metadata["firmware_source"]["tracked_changes"] = False
    current = analyse(recording(tmp_path, [row(0, metadata, "_metadata")]))
    assert current["metadata"]["ros_source"]["head"] == "c" * 40
    assert baseline["metadata"]["firmware_source"]["tracked_changes"] is True
    assert "arbitrary_nested" not in current["metadata"]
    assert compare_reports(current, baseline)["differing_metadata_conditions"] == ["firmware_source", "ros_source"]
