"""Offline, observational summaries of MCU experiments; ROS is optional for JSONL.

Receipt time aligns topics. MCU time measures telemetry continuity, never aligns
it to host clocks. Statistics are sample-weighted, not controller-rate estimates.
"""

from bisect import bisect_right
from collections import defaultdict
import hashlib
import json
import math
from pathlib import Path

import numpy as np


# Historical v1 coordinates are wheel-based; v2 uses the sagittal body origin.
TELEMETRY_V1 = (
    "version", "timestamp_s", "sequence", "dt_s", "feedback_age_s",
    "wheel_position_error_m", "pitch_error_rad", "wheel_velocity_error_mps",
    "pitch_rate_error_rad_s", "mean_offset_error_m", "mean_offset_rate_error_mps",
    "yaw_error_rad", "yaw_rate_error_rad_s", "roll_error_rad", "roll_rate_error_rad_s",
    "differential_height_error_m", "differential_height_rate_error_mps",
    "requested_torque_mean_nm", "requested_torque_differential_nm",
    "requested_offset_rate_mps", "requested_height_rate_mps",
    "limited_torque_mean_nm", "limited_torque_differential_nm",
    "limited_offset_rate_mps", "limited_height_rate_mps", "offset_m", "height_m",
    "target_offset_m", "target_height_m", "raw_offset_rate_mps", "raw_height_rate_mps",
    "filtered_offset_rate_mps", "filtered_height_rate_mps", "left_torque_nm",
    "right_torque_nm", "left_wheel_rate_rad_s", "right_wheel_rate_rad_s",
    "target_velocity_mps", "target_yaw_rate_rad_s", "sample_age_s",
)
TELEMETRY_V2 = (
    TELEMETRY_V1[:5] + ("body_position_error_m", "pitch_error_rad", "body_velocity_error_mps")
    + TELEMETRY_V1[8:]
    + ("body_position_m", "body_velocity_mps", "body_target_position_m", "body_reference_mode")
)
TELEMETRY_SCHEMAS = {1: TELEMETRY_V1, 2: TELEMETRY_V2}
INDEX = {name: index for index, name in enumerate(TELEMETRY_V1)}
EXPECTED_TOPICS = (
    "/control/telemetry", "/diagnostics", "/imu/data", "/odom", "/joint_states",
)
CAP = 20
DIAGNOSTIC_FIELD_CAP = 96


def _number(value):
    if isinstance(value, bool):
        raise ValueError("boolean is not a measurement")
    value = float(value)
    if not math.isfinite(value):
        raise ValueError("nonfinite measurement")
    return value


def _stats(values):
    a = np.asarray(values, dtype=float)
    # Scaling avoids overflow in RMS for large but finite recorded values.
    scale = float(np.max(np.abs(a)))
    return {
        "mean": float(np.mean(a / scale) * scale) if scale else 0.0,
        "rms": float(np.sqrt(np.mean((a / scale) ** 2)) * scale) if scale else 0.0,
        "abs_max": scale,
        "p95_abs": float(np.percentile(np.abs(a), 95)),
    }


def _timing(times):
    dt = np.diff(times)
    positive = dt[dt > 0]
    if not len(positive):
        return {"median_rate_hz": None, "median_gap_s": None,
                "p95_gap_s": None, "max_gap_s": None,
                "nonmonotonic_intervals": int(np.sum(dt <= 0))}
    median = float(np.median(positive))
    return {"median_rate_hz": 1.0 / median, "median_gap_s": median,
            "p95_gap_s": float(np.percentile(positive, 95)),
            "max_gap_s": float(np.max(positive)),
            "nonmonotonic_intervals": int(np.sum(dt <= 0))}


def _records(path):
    if path.suffix.lower() == ".jsonl":
        with path.open(encoding="utf-8") as stream:
            for line in stream:
                if not line.strip():
                    continue
                try:
                    yield json.loads(line)
                except (ValueError, RecursionError):
                    yield None
        return

    # Import only on the bag path: importing this module never requires ROS.
    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.convert import message_to_ordereddict
        from rosidl_runtime_py.utilities import get_message
    except ImportError as exc:
        raise RuntimeError("Bag analysis requires a sourced ROS 2 environment and rosbag2_py") from exc
    bag = path / "bag" if (path / "bag").is_dir() else path
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=""),
                rosbag2_py.ConverterOptions("", ""))
    types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    classes = {}
    while reader.has_next():
        topic, data, timestamp = reader.read_next()
        message = {}
        if topic in EXPECTED_TOPICS or topic == "/joint_state":
            try:
                if topic not in classes:
                    classes[topic] = get_message(types[topic])
                message = message_to_ordereddict(deserialize_message(data, classes[topic]))
            except Exception:  # A bad sample/type must not hide the rest of a bag.
                message = None
        yield {"receipt_s": timestamp * 1e-9, "topic": topic, "message": message}


def analyse(path: Path) -> dict:
    """Summarize a run directory, a bag directory, or passive JSONL recording.

    No services, parameter writes, model fitting, or stability decisions occur.
    Invalid records are counted and excluded, never coerced to zero.
    """
    path = Path(path)
    if not path.exists():
        raise FileNotFoundError(path)
    flags = []
    topics = defaultdict(lambda: {"count": 0, "invalid_samples": 0, "times": []})
    samples = defaultdict(list)
    states = []
    alerts = {}
    alert_count = 0
    alert_overflow = 0
    invalid_records = 0
    nonfinite_fields = 0
    unknown_schema = 0
    diagnostic_numeric = {}
    diagnostic_field_count = 0
    diagnostic_values_omitted = 0
    diagnostic_nonfinite_values = 0
    metadata = {}
    metadata_file = path / "run.json" if path.is_dir() else None
    if metadata_file is not None and metadata_file.exists():
        try:
            content = json.loads(metadata_file.read_text(encoding="utf-8"))
            if not isinstance(content, dict):
                raise ValueError("metadata must be an object")
            metadata = content
        except (ValueError, OSError):
            flags.append("invalid_run_metadata")

    missing_bag = (metadata_file is not None and metadata_file.exists()
                   and not (path / "bag").is_dir() and not (path / "metadata.yaml").exists())
    if missing_bag:
        flags.append("missing_bag")
    for record in (() if missing_bag else _records(path)):
        try:
            if not isinstance(record, dict):
                raise ValueError("invalid record")
            t = _number(record["receipt_s"])
            topic = record["topic"]
            if not isinstance(topic, str):
                raise ValueError("invalid topic")
        except (KeyError, TypeError, ValueError, OverflowError):
            invalid_records += 1
            continue
        if topic == "_metadata":
            if not metadata and isinstance(record.get("message"), dict):
                metadata = record["message"]
            continue
        topic = "/joint_states" if topic == "/joint_state" else topic
        quality = topics[topic]
        quality["count"] += 1
        quality["times"].append(t)
        message = record.get("message")
        try:
            if not isinstance(message, dict):
                raise ValueError("invalid message")
            if topic == "/control/telemetry":
                data = message["data"]
                if (not isinstance(data, (list, tuple)) or not data
                        or isinstance(data[0], bool) or not isinstance(data[0], (int, float))
                        or data[0] not in TELEMETRY_SCHEMAS
                        or len(data) != len(TELEMETRY_SCHEMAS[data[0]])):
                    unknown_schema += 1
                    raise ValueError("unsupported telemetry schema")
                layout = message.get("layout", {})
                if layout.get("dim", []) or layout.get("data_offset", 0) != 0:
                    unknown_schema += 1
                    raise ValueError("unsupported telemetry layout")
                data = [_number(v) for v in data]
                if data[0] == 2 and data[43] not in (0, 1, 2):
                    raise ValueError("invalid body reference mode")
                if (data[1] < 0 or data[2] < 0 or data[2] >= 2**32
                        or not data[2].is_integer() or data[3] <= 0
                        or min(data[4], data[39]) < 0):
                    raise ValueError("invalid telemetry timing/sequence")
                samples[topic].append((t, data, quality["count"]))
            elif topic == "/diagnostics":
                statuses = message["status"]
                if not isinstance(statuses, list):
                    raise ValueError("invalid diagnostics")
                bad_status = False
                for status in statuses:
                    try:
                        name = str(status["name"])
                        level = status["level"]
                        if isinstance(level, str) and len(level) == 1 and not level.isdigit():
                            level = ord(level)
                        elif isinstance(level, (bytes, bytearray)) and len(level) == 1:
                            level = level[0]
                        level = _number(level)
                        if level not in (0, 1, 2, 3):
                            raise ValueError("invalid diagnostic level")
                        level = int(level)
                        if level:
                            alert_count += 1
                            text = str(status.get("message", ""))[:240]
                            key = (name[:120], level, text)
                            if key in alerts:
                                alerts[key]["count"] += 1
                                alerts[key]["last_receipt_s"] = t
                            elif len(alerts) < CAP:
                                alerts[key] = {"name": key[0], "level": level,
                                               "message": text, "count": 1,
                                               "first_receipt_s": t, "last_receipt_s": t}
                            else:
                                alert_overflow += 1
                        values = {v["key"]: v["value"] for v in status.get("values", [])}
                        if status.get("hardware_id", "mcu") != "mcu":
                            continue
                        if name == "state":
                            state = str(values["state"]).removeprefix("STATE_")
                            states.append((t, state))
                        if (name.startswith(("control/linkage_", "performance/"))
                                or name in ("transport/can", "battery")):
                            for key, value in values.items():
                                if not isinstance(key, str) or not key or len(key) > 120 or len(name) > 120:
                                    continue
                                try:
                                    value = _number(value)
                                except (TypeError, ValueError, OverflowError):
                                    # Text values are expected; NaN/Inf are not measurements.
                                    try:
                                        diagnostic_nonfinite_values += int(not math.isfinite(float(value)))
                                    except (TypeError, ValueError, OverflowError):
                                        pass
                                    continue
                                fields = diagnostic_numeric.get(name, {})
                                if key not in fields:
                                    if (diagnostic_field_count >= DIAGNOSTIC_FIELD_CAP
                                            or (name not in diagnostic_numeric and len(diagnostic_numeric) >= CAP)):
                                        diagnostic_values_omitted += 1
                                        continue
                                    fields[key] = {"count": 0, "mean": 0.0, "min": value, "max": value}
                                    diagnostic_numeric[name] = fields
                                    diagnostic_field_count += 1
                                aggregate = fields[key]
                                n = aggregate["count"]
                                aggregate["mean"] = aggregate["mean"] * (n / (n + 1)) + value / (n + 1)
                                aggregate["count"] = n + 1
                                aggregate["min"] = min(aggregate["min"], value)
                                aggregate["max"] = max(aggregate["max"], value)
                    except (KeyError, TypeError, ValueError, OverflowError):
                        bad_status = True
                if bad_status:
                    raise ValueError("invalid diagnostic status")
            elif topic == "/odom":
                p = message["pose"]["pose"]["position"]
                speed = message["twist"]["twist"]["linear"]["x"]
                samples[topic].append((t, [_number(p["x"]), _number(p["y"]), _number(speed)]))
            elif topic == "/joint_states":
                names = message["name"]
                if not isinstance(names, list):
                    raise ValueError("invalid joint names")
                fields = {}
                for field in ("position", "velocity", "effort"):
                    values = message.get(field, [])
                    if len(values) not in (0, len(names)):
                        raise ValueError("invalid joint array length")
                    for name, value in zip(names, values):
                        try:
                            fields[(str(name), field)] = _number(value)
                        except (ValueError, TypeError, OverflowError):
                            nonfinite_fields += 1
                if not fields:
                    raise ValueError("no valid joint fields")
                samples[topic].append((t, fields))
            elif topic == "/imu/data":
                q = message["orientation"]
                a = np.array([_number(q[k]) for k in ("x", "y", "z", "w")])
                norm = float(np.linalg.norm(a))
                if norm < 1e-12 or not math.isfinite(norm):
                    raise ValueError("invalid quaternion")
                if message.get("orientation_covariance", [0])[0] == -1:
                    raise ValueError("orientation unavailable")
                x, y, z, w = a / norm
                angles = [math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)),
                          math.asin(float(np.clip(2*(w*y-z*x), -1, 1))),
                          math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))]
                samples[topic].append((t, angles))
        except (KeyError, IndexError, AttributeError, TypeError, ValueError, OverflowError):
            quality["invalid_samples"] += 1

    # Compare finite numeric snapshots without copying gain arrays into reports.
    fingerprints = {}
    for label in ("before", "after"):
        snapshot = metadata.get(f"mcu_{label}")
        parameters = snapshot.get("parameters") if isinstance(snapshot, dict) else None
        fingerprint = None
        if isinstance(parameters, dict) and parameters and not snapshot.get("error"):
            try:
                if any(not isinstance(k, str) or not isinstance(v, (int, float))
                       for k, v in parameters.items()):
                    raise ValueError("invalid parameter snapshot")
                normalized = {k: _number(v) for k, v in parameters.items()}
                fingerprint = hashlib.sha256(json.dumps(normalized, sort_keys=True).encode("ascii")).hexdigest()
            except (TypeError, ValueError, OverflowError):
                pass
        fingerprints[label] = fingerprint
    unchanged = None
    if all(fingerprints.values()):
        unchanged = fingerprints["before"] == fingerprints["after"]
    else:
        flags.append("missing_parameter_snapshots")
    if metadata.get("mcu_parameters_unchanged") is False:
        unchanged = False
    if unchanged is False:
        flags.append("mcu_parameters_changed")
    if metadata.get("report_matches_mcu_before") is False:
        flags.append("report_mismatch_mcu_before")
    if metadata.get("status") in ("failed", "interrupted"):
        flags.append(f"run_{metadata['status']}")
    parameter_provenance = {
        "before_sha256": fingerprints["before"], "after_sha256": fingerprints["after"],
        "mcu_parameters_unchanged": unchanged,
        "report_matches_mcu_before": (metadata.get("report_matches_mcu_before")
                                      if isinstance(metadata.get("report_matches_mcu_before"), bool) else None),
    }
    # Keep bounded revision provenance, not arbitrary nested metadata or gains.
    scalar_metadata = {}
    for key, value in metadata.items():
        if isinstance(value, float) and not math.isfinite(value):
            if "invalid_run_metadata" not in flags:
                flags.append("invalid_run_metadata")
        elif isinstance(value, (str, int, float, bool)) or value is None:
            scalar_metadata[key] = value
        elif key in ("ros_source", "firmware_source") and isinstance(value, dict):
            scalar_metadata[key] = {
                "head": value.get("head")[:64] if isinstance(value.get("head"), str) else None,
                "tracked_changes": value.get("tracked_changes") if isinstance(value.get("tracked_changes"), bool) else None,
            }
    metadata = scalar_metadata

    states.sort(key=lambda item: item[0])
    transitions = []
    for t, state in states:
        if not transitions or transitions[-1][1] != state:
            transitions.append((t, state))
    state_times = [item[0] for item in transitions]

    def epoch(t):
        i = bisect_right(state_times, t) - 1
        return i if i >= 0 and transitions[i][1] == "RUNNING" else -1

    telemetry = samples["/control/telemetry"]
    if transitions:
        selected = [row for row in telemetry if epoch(row[0]) >= 0]
        if not any(state == "RUNNING" for _, state in transitions):
            flags.append("no_running_state")
        if len(selected) < len(telemetry):
            flags.append("telemetry_outside_observed_running_excluded")
        selection = "diagnostic RUNNING timeline (receipt-time, last observed state)"
    else:
        selected = telemetry
        selection = "telemetry-only RUNNING evidence; no diagnostic state timeline"
        flags.append("missing_state_timeline")
        if not telemetry:
            flags.append("no_running_evidence")

    receipt_timing = _timing([row[0] for row in selected])
    threshold = max(0.25, 5 * (receipt_timing["median_gap_s"] or 0))
    segments = []
    for row in selected:
        split = not segments
        if segments:
            previous = segments[-1][-1]
            host_dt = row[0] - previous[0]
            mcu_dt = row[1][1] - previous[1][1]
            seq_dt = (int(row[1][2]) - int(previous[1][2])) % 2**32
            split = (host_dt <= 0 or host_dt > threshold or mcu_dt <= 0
                     or mcu_dt > threshold or seq_dt == 0 or seq_dt >= 2**31
                     or row[2] != previous[2] + 1 or row[1][0] != previous[1][0]
                     or (transitions and epoch(row[0]) != epoch(previous[0])))
        if split:
            segments.append([])
        segments[-1].append(row)
    if len(segments) > 1:
        flags.append("telemetry_discontinuities")
    if len(selected) < 2:
        flags.append("inadequate_telemetry_samples")
    if unknown_schema:
        flags.append("unsupported_telemetry_schema")
    if invalid_records or any(q["invalid_samples"] for q in topics.values()):
        flags.append("invalid_samples_excluded")

    metrics = {}
    if selected:
        data = np.asarray([row[1][:40] for row in selected])
        for name in (
            "pitch_error_rad", "roll_error_rad", "yaw_error_rad",
            "left_torque_nm", "right_torque_nm", "left_wheel_rate_rad_s",
            "right_wheel_rate_rad_s", "dt_s", "feedback_age_s", "sample_age_s",
        ):
            metrics[name] = _stats(data[:, INDEX[name]])
        for version, schema in TELEMETRY_SCHEMAS.items():
            version_data = np.asarray([row[1] for row in selected if row[1][0] == version])
            if not len(version_data):
                continue
            for index in ((5, 7) if version == 1 else (5, 7, 40, 41, 42)):
                metrics[schema[index]] = _stats(version_data[:, index])
            if version == 2:
                metrics["body_reference_mode_samples"] = {
                    name: int(np.sum(version_data[:, 43] == mode))
                    for mode, name in enumerate(("holding", "driving", "settling"))
                }
        for coordinate in ("offset", "height"):
            metrics[f"{coordinate}_tracking_error_m"] = _stats(
                data[:, INDEX[f"{coordinate}_m"]] - data[:, INDEX[f"target_{coordinate}_m"]])
        for output in ("torque_mean_nm", "torque_differential_nm", "offset_rate_mps", "height_rate_mps"):
            requested = data[:, INDEX[f"requested_{output}"]]
            limited = data[:, INDEX[f"limited_{output}"]]
            difference = requested - limited
            metrics[f"{output}_limiting"] = {
                "fraction": float(np.mean(~np.isclose(requested, limited, rtol=1e-5, atol=1e-8))),
                "difference_abs_max": float(np.max(np.abs(difference))),
            }
        for side in ("left", "right"):
            travel = 0.0
            for segment in segments:
                a = np.asarray([row[1] for row in segment])
                dt = np.diff(a[:, 1])
                v = np.abs(a[:, INDEX[f"{side}_wheel_rate_rad_s"]])
                travel += float(np.sum(dt * (v[:-1] + v[1:]) / 2))
            metrics[f"{side}_wheel_travel_rad"] = travel

    # Without state diagnostics, only select other topics within observed,
    # contiguous telemetry intervals. Never treat a whole passive log as RUNNING.
    def running(t):
        if transitions:
            return epoch(t) >= 0
        return any(segment[0][0] <= t <= segment[-1][0] for segment in segments)

    odom = [row for row in samples["/odom"] if running(row[0])]
    if odom:
        metrics["odom_forward_speed_mps"] = _stats([row[1][2] for row in odom])
        timing = _timing([row[0] for row in odom])
        limit = max(0.25, 5 * (timing["median_gap_s"] or 0))
        travel = 0.0
        displacements = []
        start = odom[0]
        previous = start
        for row in odom[1:]:
            if (0 < row[0] - previous[0] <= limit
                    and (not transitions or epoch(row[0]) == epoch(previous[0]))):
                travel += math.dist(row[1][:2], previous[1][:2])
            else:
                displacements.append(math.dist(previous[1][:2], start[1][:2]))
                start = row
            previous = row
        displacements.append(math.dist(previous[1][:2], start[1][:2]))
        metrics["odom_path_length_m"] = travel
        metrics["odom_segment_displacement_max_m"] = max(displacements)
    joints = defaultdict(list)
    for t, fields in samples["/joint_states"]:
        if running(t):
            for (name, field), value in fields.items():
                if field == "effort":
                    joints[name].append(value)
    # Per-joint efforts retain names; motor-side reported effort is not a command.
    joint_effort = {name: _stats(values) for name, values in sorted(joints.items())[:CAP]}
    imu = [row[1] for row in samples["/imu/data"] if running(row[0])]
    attitude = {f"{name}_rad": _stats(np.asarray(imu)[:, i])
                for i, name in enumerate(("roll", "pitch", "yaw"))} if imu else {}

    # Optional observational spectrum: longest eligible segment, never across gaps.
    oscillation = {"status": "insufficient_contiguous_data", "observational": True}
    eligible = [s for s in segments if len(s) > 100 and s[-1][1][1] - s[0][1][1] >= 5]
    if eligible:
        segment = max(eligible, key=lambda s: s[-1][1][1] - s[0][1][1])
        a = np.asarray([row[1] for row in segment])
        t = a[:, 1] - a[0, 1]
        step = float(np.median(np.diff(t)))
        # Bound allocations for pathological clocks; no artificial oversampling.
        count = min(int(t[-1] / step) + 1, 4 * len(t), 200000)
        uniform = np.linspace(0, t[-1], count)
        y = a[:, INDEX["pitch_error_rad"]]
        y = y - np.polyval(np.polyfit(t, y, 1), t)
        y = np.interp(uniform, t, y)
        power = np.abs(np.fft.rfft(y * np.hanning(count))) ** 2
        power[0] = 0
        total = float(np.sum(power))
        oscillation = {"status": "observed" if total > 1e-20 else "no_resolved_peak",
                       "observational": True, "signal": "pitch_error_rad",
                       "duration_s": float(t[-1]), "samples": len(segment)}
        if total > 1e-20:
            peak = int(np.argmax(power))
            oscillation.update(peak_hz=float(np.fft.rfftfreq(count, uniform[1]-uniform[0])[peak]),
                               peak_power_fraction=float(power[peak] / total))

    quality_topics = {}
    for topic, q in sorted(topics.items()):
        quality_topics[topic] = {"count": q["count"], "invalid_samples": q["invalid_samples"],
                                 **_timing(q["times"])}
    missing = [topic for topic in EXPECTED_TOPICS if topic not in topics]
    if missing:
        flags.append("missing_topics")
    if nonfinite_fields:
        flags.append("invalid_joint_fields_excluded")
    if any(q["nonmonotonic_intervals"] for q in quality_topics.values()):
        flags.append("nonmonotonic_receipt_times")
    if any(q["max_gap_s"] is not None and q["max_gap_s"] > max(0.25, 5 * q["median_gap_s"])
           for q in quality_topics.values()):
        flags.append("topic_gaps")
    if alert_count:
        flags.append("diagnostic_alerts_present")
    if len(transitions) > CAP:
        flags.append("state_transition_list_truncated")
    if diagnostic_values_omitted:
        flags.append("diagnostic_numeric_aggregates_truncated")
    if diagnostic_nonfinite_values:
        flags.append("nonfinite_diagnostic_values_excluded")
    return {
        "schema_version": 1, "source": str(path), "metadata": metadata,
        "parameter_provenance": parameter_provenance,
        "scope": selection,
        "notes": [
            "Observational only; no stability verdict, model identification, or universal success score.",
            "Control telemetry exists only RUNNING; diagnostics use last observed receipt-time state, not exact service transition time.",
            "Telemetry errors are measured minus reference; IMU attitudes are not reference errors.",
            "V1 position/velocity errors are wheel-based; V2 errors use the sagittal body origin. V2 position error is zero in DRIVING/SETTLING; velocity error is relative to commanded velocity.",
            "Wheel torques are commanded, not measured; linkage limited rates precede coordinate clamping.",
            "Feedback age is MCU receipt age; telemetry is downsampled and can miss control-loop peaks.",
            "Travel integrates only contiguous observed intervals; gaps are not filled. Statistics are sample-weighted.",
            "Diagnostic numeric aggregates cover the whole recording, including non-RUNNING periods; means are per-report, not duration-weighted. Window maxima preserve reported peaks.",
        ],
        "data_quality": {"flags": flags, "missing_topics": missing,
                         "invalid_records": invalid_records, "invalid_joint_fields": nonfinite_fields,
                         "unsupported_schema_samples": unknown_schema, "topics": quality_topics},
        "telemetry": {"supported_versions": [1, 2],
                      "version_samples": {str(v): sum(row[1][0] == v for row in selected)
                                          for v in TELEMETRY_SCHEMAS},
                      "running_samples": len(selected),
                      "excluded_by_state": len(telemetry) - len(selected),
                      "segment_count": len(segments), "gap_threshold_s": threshold,
                      "observed_duration_s": sum(s[-1][1][1]-s[0][1][1] for s in segments),
                      "longest_segment_s": max((s[-1][1][1]-s[0][1][1] for s in segments), default=0),
                      "receipt_timing": receipt_timing},
        "metrics": metrics, "joint_reported_effort": joint_effort,
        "imu_attitude": attitude, "oscillation": oscillation,
        "diagnostics": {"alert_count": alert_count, "alerts": list(alerts.values()),
                        "alerts_omitted_count": alert_overflow,
                        "numeric_scope": "whole_recording",
                        "numeric_aggregates": diagnostic_numeric,
                        "numeric_values_omitted_count": diagnostic_values_omitted,
                        "nonfinite_numeric_values": diagnostic_nonfinite_values,
                        "state_transition_count": len(transitions),
                        "state_transitions": [{"receipt_s": t, "state": state}
                                              for t, state in transitions[:CAP]]},
    }


def compare_reports(report: dict, baseline: dict) -> dict:
    """Return numeric primary metrics and signed deltas (report minus baseline)."""
    def flatten(values, prefix=""):
        result = {}
        for key, value in values.items():
            name = f"{prefix}.{key}" if prefix else key
            if isinstance(value, dict):
                result.update(flatten(value, name))
            elif isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value):
                result[name] = value
        return result

    current = flatten(report.get("metrics", {}))
    previous = flatten(baseline.get("metrics", {}))
    metrics = {}
    for name in sorted(current.keys() | previous.keys()):
        value, base = current.get(name), previous.get(name)
        metrics[name] = {"value": value, "baseline": base,
                         "delta": value - base if value is not None and base is not None else None}
    quality = {}
    for label, item in (("current", report), ("baseline", baseline)):
        metadata = item.get("metadata", {})
        quality[label] = {
            "flags": item.get("data_quality", {}).get("flags", []),
            "scope": item.get("scope"),
            "observed_duration_s": item.get("telemetry", {}).get("observed_duration_s"),
            "recorded_duration_s": metadata.get("recorded_duration_s"),
            "parameter_provenance": item.get("parameter_provenance", {}),
        }
    current_hash = report.get("parameter_provenance", {}).get("before_sha256")
    baseline_hash = baseline.get("parameter_provenance", {}).get("before_sha256")
    parameters_match = current_hash == baseline_hash if current_hash and baseline_hash else None
    differences = []
    for key in ("mode", "note", "mcu_node", "firmware_source", "ros_source"):
        current_value = report.get("metadata", {}).get(key)
        baseline_value = baseline.get("metadata", {}).get(key)
        if current_value is not None and baseline_value is not None and current_value != baseline_value:
            differences.append(key)
    return {"source": report.get("source"), "baseline_source": baseline.get("source"),
            "note": "Signed deltas only; parameters may be unmatched or unverified. Compare flags, scope, duration and references. Matching snapshots do not establish matched starting or physical conditions.",
            "quality": quality, "parameters_match_before": parameters_match,
            "differing_metadata_conditions": differences, "metrics": metrics}


def format_summary(report: dict) -> str:
    """Render a compact Markdown report, without raw diagnostics or samples."""
    def text(value):
        return str(value).replace("\n", " ").replace("\r", " ").replace("|", "\\|")

    lines = ["# Experiment Analysis", "", f"Source: `{text(report.get('source', ''))}`",
             f"Scope: {text(report.get('scope', ''))}", ""]
    quality = report.get("data_quality", {})
    lines.append("Flags: " + (", ".join(quality.get("flags", [])) or "none"))
    lines.append("Missing topics: " + (", ".join(quality.get("missing_topics", [])) or "none"))
    telemetry = report.get("telemetry", {})
    lines.append(f"Telemetry: {telemetry.get('running_samples', 0)} RUNNING samples, "
                 f"{telemetry.get('segment_count', 0)} contiguous segments, "
                 f"{telemetry.get('observed_duration_s', 0):.4g} s observed.")
    lines.extend(["", "## Primary Metrics", "", "Metric | Statistics", "--- | ---"])
    for name, value in report.get("metrics", {}).items():
        rendered = ", ".join(f"{k}={v:.5g}" for k, v in value.items()) if isinstance(value, dict) else f"{value:.5g}"
        lines.append(f"{name} | {rendered}")
    lines.extend(["", "## Topic Quality", "", "Topic | Count | Invalid | Median Hz | p95 Gap s | Max Gap s",
                  "--- | --- | --- | --- | --- | ---"])
    for topic, q in quality.get("topics", {}).items():
        values = [q.get(k) for k in ("count", "invalid_samples", "median_rate_hz", "p95_gap_s", "max_gap_s")]
        lines.append(text(topic) + " | " + " | ".join("n/a" if v is None else f"{v:.5g}" for v in values))
    diagnostics = report.get("diagnostics", {})
    lines.extend(["", "## Diagnostics", "",
                  f"Alerts: {diagnostics.get('alert_count', 0)}; omitted occurrences: {diagnostics.get('alerts_omitted_count', 0)}."])
    for alert in diagnostics.get("alerts", []):
        lines.append(f"- {text(alert['name'])}: level {alert['level']}, {text(alert['message'])} (count {alert['count']})")
    for transition in diagnostics.get("state_transitions", []):
        lines.append(f"- State at {transition['receipt_s']:.5g} s: {text(transition['state'])}")
    aggregates = diagnostics.get("numeric_aggregates", {})
    if aggregates:
        lines.extend(["", "Whole-recording numeric diagnostics (per-report means, not time-weighted):", "",
                      "Status / Field | Count | Mean | Min | Max",
                      "--- | --- | --- | --- | ---"])
        for name, fields in sorted(aggregates.items()):
            for key, aggregate in sorted(fields.items()):
                lines.append(f"{text(name)} / {text(key)} | {aggregate['count']} | "
                             f"{aggregate['mean']:.5g} | {aggregate['min']:.5g} | {aggregate['max']:.5g}")
        lines.append(f"\nNumeric values omitted by caps: {diagnostics.get('numeric_values_omitted_count', 0)}; "
                     f"nonfinite values excluded: {diagnostics.get('nonfinite_numeric_values', 0)}.")
    lines.extend(["", "## Interpretation", ""])
    for note in report.get("notes", []):
        lines.append(f"- {note}")
    lines.append("- Oscillation: " + json.dumps(report.get("oscillation", {}), sort_keys=True))
    return "\n".join(lines) + "\n"


def write_analysis(path: Path) -> dict:
    """Analyse and write summary.json/summary.md beside the recorded data."""
    path = Path(path)
    report = analyse(path)
    if path.suffix.lower() == ".jsonl":
        json_path = path.with_suffix(".summary.json")
        markdown_path = path.with_suffix(".summary.md")
    else:
        json_path = path / "summary.json"
        markdown_path = path / "summary.md"
    # Strict JSON makes nonfinite values an error rather than silently emitting NaN.
    json_path.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    markdown_path.write_text(format_summary(report), encoding="utf-8")
    return report
