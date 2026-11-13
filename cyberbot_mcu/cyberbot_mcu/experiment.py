"""Passively record reproducible experiments and analyse them offline."""

import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import shutil
import signal
import subprocess
import time


DEFAULT_ROOT = Path("docs/lqr_tuning")
TOPICS = (
    "/control/telemetry", "/imu/data", "/odom", "/joint_states", "/joint_state",
    "/diagnostics", "/battery", "/cmd_vel", "/cmd_vel_stamped", "/joy", "/body_pose",
    "/parameter_events", "/rosout", "/tf", "/tf_static", "/clock",
)


def positive(value):
    value = float(value)
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError("must be finite and positive")
    return value


def arguments(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=DEFAULT_ROOT)
    commands = parser.add_subparsers(dest="command", required=True)
    record = commands.add_parser("record", help="Passive foreground recording; Ctrl-C finishes it")
    record.add_argument("--duration", type=positive, default=30.0)
    record.add_argument("--profile", type=Path)
    record.add_argument("--report", type=Path, help="YAML from configure --yaml-output")
    record.add_argument("--note", default="", help="Ground, restraint, disturbance, observations")
    record.add_argument("--topic", action="append", default=[], help="Additional topic; repeatable")
    record.add_argument("--mcu-node", default="/mcu")
    record.add_argument("--no-analysis", action="store_true")
    commands.add_parser("running", help="Explicit /running service call only; no recording or tuning")
    commands.add_parser("idle", help="Explicit /idle service call only; never called by recording")
    analyse = commands.add_parser("analyse", help="Write compact summary.json and summary.md")
    analyse.add_argument("run", nargs="?", default="latest")
    analyse.add_argument("--full", action="store_true", help="Print full Markdown instead of the short digest")
    compare = commands.add_parser("compare", help="Compare primary metrics, without a success score")
    compare.add_argument("run", nargs="?", default="latest")
    compare.add_argument("baseline", nargs="?", default="previous")
    return parser.parse_args(argv)


def resolve_run(value, root):
    if value not in ("latest", "previous"):
        path = Path(value)
        if path.exists():
            return path
        path = root / value
        if path.exists():
            return path
        raise ValueError(f"run not found: {value}")
    runs = sorted((p for p in root.iterdir() if p.is_dir() and (p / "run.json").is_file()),
                  key=lambda p: p.name, reverse=True) if root.exists() else []
    index = 0 if value == "latest" else 1
    if len(runs) <= index:
        raise ValueError(f"no {value} experiment under {root}; pass a JSONL path for legacy data")
    return runs[index]


def _json(path, value):
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    temporary.replace(path)


def print_digest(report):
    print(f"SOURCE {report['source']}")
    print("FLAGS " + (", ".join(report["data_quality"]["flags"]) or "none"))
    telemetry = report["telemetry"]
    print(f"RUNNING samples={telemetry['running_samples']} segments={telemetry['segment_count']} "
          f"observed_s={telemetry['observed_duration_s']:.4g}")
    for name in ("pitch_error_rad", "roll_error_rad",
                 "wheel_position_error_m", "wheel_velocity_error_mps",
                 "body_position_error_m", "body_velocity_error_mps",
                 "odom_forward_speed_mps", "left_torque_nm", "right_torque_nm",
                 "dt_s", "feedback_age_s", "offset_tracking_error_m", "height_tracking_error_m"):
        value = report["metrics"].get(name)
        if value:
            print(f"{name}: mean={value['mean']:.4g} rms={value['rms']:.4g} max_abs={value['abs_max']:.4g}")
    modes = report["metrics"].get("body_reference_mode_samples")
    if modes is not None:
        print("body_reference_mode_samples: " + " ".join(
            f"{name}={modes[name]}" for name in ("holding", "driving", "settling")))
    for name, value in report["metrics"].items():
        if name.endswith("_limiting"):
            print(f"{name}: fraction={value['fraction']:.4g}")
    print("DIAGNOSTIC_ALERTS " + str(report["diagnostics"]["alert_count"]))
    print("Full results: summary.json and summary.md beside the recording.")


def _revision(path):
    try:
        revision = subprocess.run(["git", "rev-parse", "HEAD"], cwd=path,
                                  capture_output=True, text=True, timeout=3, check=True).stdout.strip()
        dirty = subprocess.run(["git", "status", "--porcelain", "--untracked-files=no"], cwd=path,
                               capture_output=True, text=True, timeout=3, check=True).stdout.strip()
        return {"head": revision, "tracked_changes": bool(dirty)}
    except (OSError, subprocess.SubprocessError):
        return {"head": None, "tracked_changes": None}


def _wait(node, future, timeout=5.0):
    import rclpy
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        future.cancel()
        raise RuntimeError("ROS request timed out; hardware state is unknown")
    result = future.result()
    if result is None:
        raise RuntimeError("ROS request returned no response")
    return result


def _snapshot(node, mcu_node):
    from rclpy.parameter_client import AsyncParameterClient
    from .lqr import GAIN_NAMES
    names = [*GAIN_NAMES, "balance_pitch_rad", "lqr.sample_period_s"]
    client = AsyncParameterClient(node, mcu_node)
    if not client.wait_for_services(timeout_sec=3.0):
        return {"error": f"parameter services for {mcu_node} unavailable"}
    try:
        response = _wait(node, client.get_parameters(names))
        if len(response.values) != len(names):
            raise RuntimeError("incomplete MCU parameter response")
        values = {}
        for name, value in zip(names, response.values):
            if value.type != 3 or not math.isfinite(value.double_value):
                raise RuntimeError(f"missing/nonfinite double parameter: {name}")
            values[name] = value.double_value
        return {"parameters": values, "utc": datetime.now(timezone.utc).isoformat()}
    except RuntimeError as error:
        return {"error": str(error)}


def _trigger(node, name):
    from std_srvs.srv import Trigger
    client = node.create_client(Trigger, name)
    try:
        if not client.wait_for_service(timeout_sec=3.0):
            raise RuntimeError(f"{name} unavailable; hardware state is unknown")
        result = _wait(node, client.call_async(Trigger.Request()))
        if not result.success:
            raise RuntimeError(f"{name} rejected: {result.message}")
        print(f"{name}: {result.message}", flush=True)
    finally:
        node.destroy_client(client)


def _report_match(report, snapshot):
    """A supplied report is provenance, not proof of what the MCU accepted."""
    import yaml
    document = yaml.safe_load(report.read_text(encoding="utf-8"))
    if not isinstance(document, dict) or not isinstance(document.get("gains"), dict):
        raise ValueError("--report must be a configure YAML report with gains")
    expected = {**document["gains"], "balance_pitch_rad": document.get("balance_pitch_rad", 0),
                "lqr.sample_period_s": document.get("sample_period_s")}
    actual = snapshot.get("parameters", {})
    return bool(actual) and expected.keys() == actual.keys() and all(
        isinstance(value, (int, float)) and math.isfinite(value)
        and math.isclose(value, actual[name], rel_tol=1e-6, abs_tol=1e-6)
        for name, value in expected.items())


def record(node, args):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    import rosbag2_py
    from rosidl_runtime_py.utilities import get_message
    from ament_index_python.packages import get_package_share_directory

    for source in (args.profile, args.report):
        if source and not source.is_file():
            raise ValueError(f"artifact not found: {source}")
    args.root.mkdir(parents=True, exist_ok=True)
    run = args.root / datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
    run.mkdir()
    metadata = {
        "schema_version": 1, "utc_start": datetime.now(timezone.utc).isoformat(),
        "mode": "passive; no state, command or parameter writes", "note": args.note,
        "requested_duration_s": args.duration, "status": "initializing",
        "ros_source": _revision(Path.cwd()),
        "firmware_source": _revision(Path.cwd().parent / "esp-cyberbot"),
        "firmware_identity_note": "Source revisions do not identify the flashed firmware.",
        "mcu_node": args.mcu_node,
    }
    _json(run / "run.json", metadata)
    writer = None
    subscriptions = {}
    counts = {}
    topic_types = {}
    errors = []
    started = None
    try:
        for source, name in ((args.profile, "profile.yaml"), (args.report, "gains.yaml")):
            if source:
                shutil.copyfile(source, run / name)
        try:
            sdf = Path(get_package_share_directory("cyberbot_description")) / "sdf/robot.sdf"
            shutil.copyfile(sdf, run / "robot.sdf")
        except (OSError, LookupError) as error:
            errors.append(f"SDF snapshot: {error}")
        metadata["mcu_before"] = _snapshot(node, args.mcu_node)
        if args.report:
            metadata["report_matches_mcu_before"] = _report_match(args.report, metadata["mcu_before"])
        writer = rosbag2_py.SequentialWriter()
        writer.open(rosbag2_py.StorageOptions(uri=str(run / "bag"), storage_id="sqlite3"),
                    rosbag2_py.ConverterOptions("", ""))
        wanted = set(TOPICS) | set(args.topic)

        def discover():
            for topic, types in node.get_topic_names_and_types():
                if topic not in wanted or topic in subscriptions:
                    continue
                if len(types) != 1:
                    if f"ambiguous topic type: {topic}" not in errors:
                        errors.append(f"ambiguous topic type: {topic}")
                    continue
                cls = get_message(types[0])
                writer.create_topic(rosbag2_py.TopicMetadata(
                    id=len(subscriptions) + 1, name=topic, type=types[0], serialization_format="cdr"))
                latched = topic == "/tf_static"
                qos = QoSProfile(depth=100,
                    reliability=ReliabilityPolicy.RELIABLE if latched else ReliabilityPolicy.BEST_EFFORT,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE)

                def receive(data, name=topic):
                    writer.write(name, data, time.time_ns())
                    counts[name] = counts.get(name, 0) + 1

                subscriptions[topic] = node.create_subscription(cls, topic, receive, qos, raw=True)
                topic_types[topic] = types[0]

        started = time.monotonic()
        metadata["status"] = "recording"
        metadata["bag_utc_start"] = datetime.now(timezone.utc).isoformat()
        _json(run / "run.json", metadata)
        print(f"RECORDING {run}\nPassive; RUNNING/IDLE remain manual service calls. Ctrl-C finishes recording only.", flush=True)
        next_discovery = started
        while time.monotonic() - started < args.duration:
            if time.monotonic() >= next_discovery:
                discover()
                next_discovery = time.monotonic() + 0.5
            rclpy.spin_once(node, timeout_sec=0.05)
        metadata["status"] = "complete"
    except KeyboardInterrupt:
        metadata["status"] = "interrupted"
    except Exception as error:
        metadata["status"] = "failed"
        errors.append(str(error))
        raise
    finally:
        for subscription in subscriptions.values():
            node.destroy_subscription(subscription)
        if writer is not None:
            try:
                writer.close()
            except Exception as error:
                metadata["status"] = "failed"
                errors.append(f"bag close: {error}")
        metadata["recorded_duration_s"] = time.monotonic() - started if started is not None else 0
        metadata["utc_end"] = datetime.now(timezone.utc).isoformat()
        metadata["topic_counts"] = counts
        metadata["topic_types"] = topic_types
        metadata["errors"] = errors
        _json(run / "run.json", metadata)
    metadata["mcu_after"] = _snapshot(node, args.mcu_node)
    before = metadata["mcu_before"].get("parameters")
    after = metadata["mcu_after"].get("parameters")
    metadata["mcu_parameters_unchanged"] = before == after if before and after else None
    _json(run / "run.json", metadata)
    if errors:
        print("Recording warnings: " + "; ".join(errors), flush=True)
    if not args.no_analysis:
        from .experiment_analysis import write_analysis
        print_digest(write_analysis(run))
    print(f"RUN {run}", flush=True)
    return run


def main(argv=None):
    args = arguments(argv)
    try:
        if args.command in ("analyse", "compare"):
            from .experiment_analysis import write_analysis, format_summary, compare_reports, analyse
            run = resolve_run(args.run, args.root)
            if args.command == "analyse":
                report = write_analysis(run)
                if args.full:
                    print(format_summary(report))
                else:
                    print_digest(report)
            else:
                baseline = resolve_run(args.baseline, args.root)
                comparison = compare_reports(analyse(run), analyse(baseline))
                _json(run / "comparison.json" if run.is_dir() else run.with_suffix(".comparison.json"), comparison)
                print(comparison["note"])
                for label, context in comparison["quality"].items():
                    print(f"{label}: flags={','.join(context['flags']) or 'none'} "
                          f"observed_s={context['observed_duration_s']}")
                print("Different conditions: " + (", ".join(comparison["differing_metadata_conditions"]) or "none recorded"))
                print("Metric | Current | Baseline | Delta\n--- | --- | --- | ---")
                for name, row in comparison["metrics"].items():
                    # The full comparison stays on disk; CLI output favors primary statistics.
                    if name.endswith((".mean", ".p95_abs", ".difference_abs_max")):
                        continue
                    print(name + " | " + " | ".join("n/a" if row[k] is None else f"{row[k]:.5g}"
                          for k in ("value", "baseline", "delta")))
            return

        import rclpy
        from rclpy.signals import SignalHandlerOptions
        def interrupted(signum, frame):
            raise KeyboardInterrupt
        previous = {s: signal.signal(s, interrupted) for s in (signal.SIGINT, signal.SIGTERM)}
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node("cyberbot_experiment")
        try:
            if args.command == "record":
                record(node, args)
            else:
                _trigger(node, "/" + args.command)
        finally:
            node.destroy_node()
            rclpy.shutdown()
            for sig, handler in previous.items():
                signal.signal(sig, handler)
    except KeyboardInterrupt:
        raise SystemExit(130)
    except (RuntimeError, ValueError, OSError, ImportError) as error:
        raise SystemExit(f"Experiment failed: {error}") from error


if __name__ == "__main__":
    main()
