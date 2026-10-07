"""Calculate and optionally configure the MCU LQR controller."""

import argparse
from datetime import datetime, timezone
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
import yaml

from .lqr import (
    DEFAULT_Q_DIAGONAL,
    DEFAULT_R_DIAGONAL,
    LqrModel,
    calculate_discrete_lqr,
    gain_parameters,
    parse_robot_inertia,
)


def _arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Calculate LQR gains from the robot SDF and configure /mcu."
    )
    parser.add_argument(
        "--sdf",
        type=Path,
        help="Robot SDF path (default: cyberbot_description/sdf/robot.sdf).",
    )
    parser.add_argument("--mcu-node", default="/mcu", help="MCU ROS node name.")
    parser.add_argument("--apply", action="store_true", help="Atomically write the gains to the MCU.")
    parser.add_argument("--yaml-output", type=Path, help="Write model and result to this YAML file.")
    parser.add_argument("--sample-period", type=float, default=0.05, help="MCU control period in seconds.")
    parser.add_argument("--com-height", type=float, default=0.12510979, help="Neutral COM height above axle in meters.")
    parser.add_argument("--wheel-radius", type=float, default=0.085, help="Wheel radius in meters.")
    parser.add_argument("--rotational-damping", type=float, default=0.05, help="Wheel damping in Nm s/rad.")
    parser.add_argument("--body-servo-time-constant", type=float, default=0.30, help="Body servo time constant in seconds.")
    parser.add_argument("--q", type=float, nargs=6, default=DEFAULT_Q_DIAGONAL, metavar="Q", help="Six Q diagonal values.")
    parser.add_argument("--r", type=float, nargs=2, default=DEFAULT_R_DIAGONAL, metavar="R", help="Two R diagonal values.")
    return parser.parse_args()


def _default_sdf_path() -> Path:
    return Path(get_package_share_directory("cyberbot_description")) / "sdf" / "robot.sdf"


def _report(
    sdf_path: Path,
    model: LqrModel,
    result,
    sample_period_s: float,
    q: tuple[float, ...],
    r: tuple[float, ...],
) -> dict:
    gains = gain_parameters(result)
    return {
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "sdf": str(sdf_path),
        "model": {
            "body_mass_kg": model.robot.body_mass_kg,
            "body_pitch_inertia_kg_m2": model.robot.body_pitch_inertia_kg_m2,
            "wheel_mass_kg": model.robot.wheel_mass_kg,
            "com_height_above_axle_m": model.com_height_above_axle_m,
            "wheel_radius_m": model.wheel_radius_m,
            "rotational_damping_nm_s_per_rad": model.rotational_damping_nm_s_per_rad,
            "body_servo_time_constant_s": model.body_servo_time_constant_s,
        },
        "sample_period_s": sample_period_s,
        "q_diagonal": list(q),
        "r_diagonal": list(r),
        "gains": gains,
        "closed_loop_poles": [
            {"real": float(pole.real), "imag": float(pole.imag)} for pole in result.poles
        ],
    }


def _apply_gains(node, mcu_node: str, gains: dict[str, float]) -> None:
    client = AsyncParameterClient(node, mcu_node)
    if not client.wait_for_services(timeout_sec=10.0):
        raise RuntimeError(f"parameter services for {mcu_node} are unavailable")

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
    sdf_path = args.sdf or _default_sdf_path()
    q = tuple(args.q)
    r = tuple(args.r)
    try:
        robot = parse_robot_inertia(sdf_path)
        model = LqrModel(
            robot=robot,
            com_height_above_axle_m=args.com_height,
            wheel_radius_m=args.wheel_radius,
            rotational_damping_nm_s_per_rad=args.rotational_damping,
            body_servo_time_constant_s=args.body_servo_time_constant,
        )
        result = calculate_discrete_lqr(model, args.sample_period, q, r)
    except (OSError, ValueError) as error:
        raise SystemExit(f"LQR calculation failed: {error}") from error

    gains = gain_parameters(result)
    print("Calculated discrete LQR gains:")
    for name, value in gains.items():
        print(f"  {name}: {value:.9g}")
    print("Closed-loop pole magnitudes:", ", ".join(f"{abs(pole):.6f}" for pole in result.poles))

    report = _report(sdf_path, model, result, args.sample_period, q, r)
    report["applied"] = False

    if args.apply:
        rclpy.init(args=None)
        node = rclpy.create_node("lqr_configurator")
        try:
            _apply_gains(node, args.mcu_node, gains)
            report["applied"] = True
            report["mcu_node"] = args.mcu_node
            print(f"Applied all {len(gains)} gains atomically to {args.mcu_node}.")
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
