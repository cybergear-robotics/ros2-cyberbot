"""ROS 2 node that recalculates LQR gains from live input parameters."""

import argparse
import time
from pathlib import Path

import rclpy
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor, SetParametersResult
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient

from .lqr import gain_parameters
from .tuning import (
    PARAMETER_DESCRIPTIONS,
    TUNABLE_PARAMETER_NAMES,
    TuningConfig,
    load_profile,
)


RANGES = {
    "model.body_mass_kg": (0.01, 100.0),
    "model.body_pitch_inertia_kg_m2": (0.000001, 10.0),
    "model.wheel_mass_kg": (0.01, 100.0),
    "model.com_height_above_axle_m": (0.001, 2.0),
    "model.wheel_radius_m": (0.001, 1.0),
    "model.rotational_damping_nm_s_per_rad": (0.000001, 100.0),
    "model.body_servo_time_constant_s": (0.001, 10.0),
    "model.gravity_mps2": (0.1, 30.0),
}


def _descriptor(name: str) -> ParameterDescriptor:
    lower, upper = RANGES.get(name, (0.000001, 1000000.0))
    return ParameterDescriptor(
        description=PARAMETER_DESCRIPTIONS[name],
        floating_point_range=[FloatingPointRange(from_value=lower, to_value=upper, step=0.0)],
    )


class LqrTuner(Node):
    """Own the solver inputs and optionally apply candidates in simulation."""

    def __init__(self, initial: TuningConfig, mcu_node: str, auto_apply_simulation: bool):
        super().__init__("lqr_tuner")
        self._config = initial
        self._result = initial.calculate()
        self._mcu_node = mcu_node
        self._auto_apply = auto_apply_simulation
        self._client = AsyncParameterClient(self, mcu_node) if auto_apply_simulation else None
        self._apply_due_at: float | None = None
        self._apply_in_progress = False
        self._last_error = ""
        for name in TUNABLE_PARAMETER_NAMES:
            value = initial.values[name]
            self.declare_parameter(name, value, _descriptor(name))
        self.add_on_set_parameters_callback(self._parameters_changed)
        self.create_timer(0.05, self._process_auto_apply)
        self.get_logger().info(
            "LQR tuner ready%s" % ("; simulation auto-apply enabled" if auto_apply_simulation else "")
        )

    def _parameters_changed(self, parameters: list[Parameter]) -> SetParametersResult:
        updates = {
            parameter.name: parameter.value
            for parameter in parameters
            if parameter.name in TUNABLE_PARAMETER_NAMES
        }
        if not updates:
            return SetParametersResult(successful=True)
        try:
            candidate = self._config.with_updates(updates)
            result = candidate.calculate()
        except (TypeError, ValueError) as error:
            return SetParametersResult(successful=False, reason=str(error))
        self._config = candidate
        self._result = result
        self._last_error = ""
        if self._auto_apply:
            self._apply_due_at = time.monotonic() + 0.15
        self.get_logger().info(
            "candidate accepted; largest closed-loop pole is %.6f" % max(abs(pole) for pole in result.poles)
        )
        return SetParametersResult(successful=True)

    def _process_auto_apply(self) -> None:
        if not self._auto_apply or self._apply_in_progress or self._apply_due_at is None:
            return
        if time.monotonic() < self._apply_due_at:
            return
        self._apply_due_at = None
        if not self._client.wait_for_services(timeout_sec=0.0):
            self._last_error = f"parameter services for {self._mcu_node} are unavailable"
            self._apply_due_at = time.monotonic() + 1.0
            return
        gains = gain_parameters(self._result)
        parameters = [Parameter(name, Parameter.Type.DOUBLE, value) for name, value in gains.items()]
        self._apply_in_progress = True
        future = self._client.set_parameters(parameters)
        future.add_done_callback(self._auto_apply_finished)

    def _auto_apply_finished(self, future) -> None:
        self._apply_in_progress = False
        try:
            response = future.result()
            failures = [result.reason for result in response.results if not result.successful]
            if failures:
                self._last_error = "; ".join(failures)
                self.get_logger().error(f"MCU rejected LQR gain set: {self._last_error}")
                return
            self.get_logger().info("applied complete LQR gain set to simulation MCU")
        except Exception as error:  # rclpy futures expose transport errors here.
            self._last_error = str(error)
            self.get_logger().error(f"could not apply LQR gain set: {error}")


def _arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Run the parameterized Cyberbot LQR solver.")
    parser.add_argument("--profile", type=Path, help="YAML input profile to load before startup.")
    parser.add_argument("--mcu-node", default="/mcu", help="MCU ROS node name.")
    parser.add_argument(
        "--auto-apply-simulation",
        action="store_true",
        help="Debounce parameter edits and automatically apply gains; simulation only.",
    )
    return parser.parse_args()


def main() -> None:
    args = _arguments()
    try:
        initial = (
            load_profile(args.profile, allowed_parameters=TUNABLE_PARAMETER_NAMES)
            if args.profile else TuningConfig.defaults()
        )
        initial.calculate()
    except (OSError, ValueError) as error:
        raise SystemExit(f"invalid LQR profile: {error}") from error
    rclpy.init(args=None)
    node = LqrTuner(initial, args.mcu_node, args.auto_apply_simulation)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
