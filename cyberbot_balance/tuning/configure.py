"""Calculate and optionally configure the MCU LQR controller."""

import argparse
from dataclasses import replace
from datetime import datetime, timezone
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
import yaml

from .lqr import (
    DEFAULT_SAMPLE_PERIOD_S,
    INPUT_NAMES,
    LqrModel,
    NEUTRAL_BASE_HEIGHT_ABOVE_AXLE_M,
    STATE_NAMES,
    calculate_discrete_lqr,
    controller_parameters,
    gain_parameters,
    parse_robot_mjcf_inertia,
    validate_mcu_sample_period,
)
from .tuning import TUNABLE_PARAMETER_NAMES, TuningConfig, load_profile


def _arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Calculate LQR gains from the robot MJCF and optionally configure /mcu."
    )
    parser.add_argument(
        "--mjcf",
        type=Path,
        help="Robot MJCF path (default: cyberbot_description/mjcf/robot.xml).",
    )
    parser.add_argument("--mcu-node", default="/mcu", help="MCU ROS node name.")
    parser.add_argument("--apply", action="store_true", help="Atomically write the gains to the MCU.")
    parser.add_argument("--yaml-output", type=Path, help="Write model and result to this YAML file.")
    parser.add_argument("--profile", type=Path, help="Load the same input profile as lqr_tuner; CLI values override it.")
    parser.add_argument("--balance-pitch-rad", type=float, help="Manual balance reference in rad, within +/-5 degrees.")
    parser.add_argument("--sample-period-s", type=float, default=DEFAULT_SAMPLE_PERIOD_S,
                        help="Nominal IMU-driven control period in s (default: 1/225). Must match the MCU.")
    parser.add_argument("--rotational-damping", type=float, help="Wheel damping in Nm s/rad.")
    parser.add_argument("--body-servo-time-constant", type=float, help="Body servo time constant in seconds.")
    parser.add_argument("--q", type=float, nargs=12, metavar="Q",
                        help=f"Q diagonal in base-origin coordinates, ordered as: {', '.join(STATE_NAMES)}.")
    parser.add_argument("--r", type=float, nargs=4, metavar="R", help="Four R diagonal values.")
    return parser.parse_args()


def _default_mjcf_path() -> Path:
    return Path(get_package_share_directory("cyberbot_description")) / "mjcf" / "robot.xml"


def _report(
    mjcf_path: Path,
    model: LqrModel,
    result,
    sample_period_s: float,
    q: tuple[float, ...],
    r: tuple[float, ...],
    balance_pitch_rad: float = 0.0,
) -> dict:
    gains = gain_parameters(result)
    return {
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "mjcf": str(mjcf_path),
        "model": {
            "body_mass_kg": model.robot.body_mass_kg,
            "body_pitch_inertia_kg_m2": model.robot.body_pitch_inertia_kg_m2,
            "body_roll_inertia_kg_m2": model.robot.body_roll_inertia_kg_m2,
            "body_yaw_inertia_kg_m2": model.robot.body_yaw_inertia_kg_m2,
            "left_wheel_mass_kg": model.robot.left_wheel_mass_kg,
            "right_wheel_mass_kg": model.robot.right_wheel_mass_kg,
            "left_linkage_mass_kg": model.robot.left_linkage_mass_kg,
            "right_linkage_mass_kg": model.robot.right_linkage_mass_kg,
            "com_height_above_axle_m": model.com_height_above_axle_m,
            "neutral_base_height_above_axle_m": NEUTRAL_BASE_HEIGHT_ABOVE_AXLE_M,
            "wheel_radius_m": model.wheel_radius_m,
            "wheel_track_m": model.wheel_track_m,
            "rotational_damping_nm_s_per_rad": model.rotational_damping_nm_s_per_rad,
            "yaw_damping_nm_s_per_rad": model.yaw_damping_nm_s_per_rad,
            "body_servo_time_constant_s": model.body_servo_time_constant_s,
            "roll_support_stiffness_nm_per_rad": model.roll_support_stiffness_nm_per_rad,
            "roll_support_damping_nm_s_per_rad": model.roll_support_damping_nm_s_per_rad,
        },
        "balance_pitch_rad": balance_pitch_rad,
        "sample_period_s": sample_period_s,
        "state_names": list(STATE_NAMES),
        "input_names": list(INPUT_NAMES),
        "q_diagonal": list(q),
        "r_diagonal": list(r),
        "gains": gains,
        "closed_loop_poles": [
            {"real": float(pole.real), "imag": float(pole.imag)} for pole in result.poles
        ],
        "velocity_settling_reduced_poles": [
            {"real": float(pole.real), "imag": float(pole.imag)} for pole in result.velocity_poles
        ],
    }


def _apply_gains(node, mcu_node: str, gains: dict[str, float], sample_period_s: float) -> None:
    client = AsyncParameterClient(node, mcu_node)
    if not client.wait_for_services(timeout_sec=10.0):
        raise RuntimeError(f"parameter services for {mcu_node} are unavailable")

    period_future = client.get_parameters(["lqr.sample_period_s"])
    rclpy.spin_until_future_complete(node, period_future, timeout_sec=10.0)
    period_response = period_future.result()
    if (period_response is None or len(period_response.values) != 1
            or period_response.values[0].type != Parameter.Type.DOUBLE.value):
        raise RuntimeError("MCU does not expose lqr.sample_period_s; update the firmware before applying gains")
    try:
        validate_mcu_sample_period(period_response.values[0].double_value, sample_period_s)
    except ValueError as error:
        raise RuntimeError(str(error)) from error

    parameters = [Parameter(name, Parameter.Type.DOUBLE, value) for name, value in gains.items()]
    # micro-ROS rclc_parameter does not implement SetParametersAtomically.
    # One SetParameters request still delivers all values before the MCU's
    # pending-gain processing, which activates only complete gain sets.
    future = client.set_parameters(parameters)
    rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
    response = future.result()
    if response is None:
        raise RuntimeError("timed out while setting MCU parameters")
    for name, result in zip(gains, response.results, strict=True):
        if not result.successful:
            raise RuntimeError(f"MCU rejected {name}: {result.reason}")

    verify_future = client.get_parameters(list(gains))
    rclpy.spin_until_future_complete(node, verify_future, timeout_sec=10.0)
    configured = verify_future.result()
    if configured is None:
        raise RuntimeError("timed out while reading MCU parameters")
    for name, value in zip(gains, configured.values, strict=True):
        expected = gains[name]
        if value.type != Parameter.Type.DOUBLE.value or abs(value.double_value - expected) > 1e-6:
            raise RuntimeError(f"MCU did not retain {name}: {value.double_value!r}")


def main() -> None:
    args = _arguments()
    mjcf_path = args.mjcf or _default_mjcf_path()
    try:
        config = TuningConfig.defaults().with_updates({"solver.sample_period_s": args.sample_period_s})
        if args.profile:
            config = load_profile(args.profile, defaults=config, allowed_parameters=TUNABLE_PARAMETER_NAMES)
        updates = {}
        for option, name in (
            (args.balance_pitch_rad, "balance_pitch_rad"),
            (args.rotational_damping, "model.rotational_damping_nm_s_per_rad"),
            (args.body_servo_time_constant, "model.body_servo_time_constant_s"),
        ):
            if option is not None:
                updates[name] = option
        if args.q is not None:
            updates.update(zip((f"cost.q.{name}" for name in STATE_NAMES), args.q, strict=True))
        if args.r is not None:
            updates.update(zip((f"cost.r.{name}" for name in INPUT_NAMES), args.r, strict=True))
        config = config.with_updates(updates)
        q = tuple(config.values[f"cost.q.{name}"] for name in STATE_NAMES)
        r = tuple(config.values[f"cost.r.{name}"] for name in INPUT_NAMES)
        robot = parse_robot_mjcf_inertia(mjcf_path)
        model = replace(config.model(), robot=robot)
        result = calculate_discrete_lqr(model, args.sample_period_s, q, r)
        parameters = controller_parameters(result, config.values["balance_pitch_rad"])
    except (OSError, ValueError) as error:
        raise SystemExit(f"LQR calculation failed: {error}") from error

    gains = gain_parameters(result)
    print("Calculated discrete LQR gains:")
    for name, value in gains.items():
        print(f"  {name}: {value:.9g}")
    print("Closed-loop pole magnitudes:", ", ".join(f"{abs(pole):.6f}" for pole in result.poles))

    print(f"Manual balance pitch reference: {config.values['balance_pitch_rad']:.9g} rad")
    print(f"Nominal IMU-driven sample period: {args.sample_period_s:.9g} s")
    report = _report(mjcf_path, model, result, args.sample_period_s, q, r, config.values["balance_pitch_rad"])
    report["applied"] = False

    if args.apply:
        rclpy.init(args=None)
        node = rclpy.create_node("lqr_configurator")
        try:
            _apply_gains(node, args.mcu_node, parameters, args.sample_period_s)
            report["applied"] = True
            report["mcu_node"] = args.mcu_node
            print(f"Applied all {len(gains)} gains and balance_pitch_rad to {args.mcu_node}.")
        except RuntimeError as error:
            raise SystemExit(f"MCU configuration failed: {error}") from error
        finally:
            node.destroy_node()
            rclpy.shutdown()
    else:
        print("Dry run only. Pass --apply to write gains to the MCU.")

    if args.yaml_output:
        with args.yaml_output.open("w", encoding="ascii") as output:
            yaml.safe_dump(report, output, sort_keys=False)
        print(f"Wrote LQR report to {args.yaml_output}.")


if __name__ == "__main__":
    main()
