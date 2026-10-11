"""Curses TUI for the live ``/lqr_tuner`` ROS 2 parameter node."""

import argparse
import curses
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient

from .lqr import gain_parameters
from .tuning import (
    PARAMETER_DESCRIPTIONS,
    TUNABLE_PARAMETER_NAMES,
    TuningConfig,
    load_profile,
    save_profile,
)


PARAMETER_NAMES = TUNABLE_PARAMETER_NAMES
LINEAR_STEPS = {
    "model.body_mass_kg": 0.05,
    "model.body_pitch_inertia_kg_m2": 0.0005,
    "model.wheel_mass_kg": 0.05,
    "model.com_height_above_axle_m": 0.002,
    "model.wheel_radius_m": 0.001,
    "model.rotational_damping_nm_s_per_rad": 0.005,
    "model.body_servo_time_constant_s": 0.01,
}


class LqrTui(Node):
    def __init__(self, tuner_node: str, profile: Path | None):
        super().__init__("lqr_tui")
        self._client = AsyncParameterClient(self, tuner_node)
        self._tuner_node = tuner_node
        self._profile = profile
        self._config = TuningConfig.defaults()
        self._message = "Connecting to tuner..."

    def _wait(self, future, timeout_sec: float = 2.0):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout_sec)
        if not future.done():
            raise RuntimeError("request timed out")
        return future.result()

    def refresh(self) -> None:
        if not self._client.wait_for_services(timeout_sec=1.0):
            raise RuntimeError(f"parameter services for {self._tuner_node} are unavailable")
        values = self._wait(self._client.get_parameters(PARAMETER_NAMES))
        updates = {
            name: value.double_value
            for name, value in zip(PARAMETER_NAMES, values.values, strict=True)
            if value.type == Parameter.Type.DOUBLE.value
        }
        self._config = self._config.with_updates(updates)
        self._message = "Values refreshed."

    def set_values(self, updates: dict[str, float]) -> None:
        parameters = [Parameter(name, Parameter.Type.DOUBLE, value) for name, value in updates.items()]
        response = self._wait(self._client.set_parameters(parameters))
        errors = [result.reason for result in response.results if not result.successful]
        if errors:
            raise RuntimeError("; ".join(errors))
        self._config = self._config.with_updates(updates)
        self._message = "Candidate accepted; simulation auto-apply may be pending."

    def edit_delta(self, name: str, direction: int) -> None:
        value = self._config.values[name]
        if name.startswith("cost."):
            value *= 1.1 if direction > 0 else 1.0 / 1.1
        else:
            value += direction * LINEAR_STEPS[name]
        self.set_values({name: value})

    def load_profile(self) -> None:
        if not self._profile:
            raise RuntimeError("start with --profile PATH to use load/save")
        config = load_profile(self._profile, self._config, TUNABLE_PARAMETER_NAMES)
        self.set_values(config.values)
        self._message = f"Loaded {self._profile}."

    def save_profile(self) -> None:
        if not self._profile:
            raise RuntimeError("start with --profile PATH to use load/save")
        save_profile(self._profile, self._config)
        self._message = f"Saved {self._profile}."

    def run(self, screen) -> None:
        curses.curs_set(0)
        screen.nodelay(True)
        selected = 0
        show_gains = False
        try:
            self.refresh()
        except RuntimeError as error:
            self._message = str(error)
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.0)
            screen.erase()
            height, width = screen.getmaxyx()
            try:
                self._draw(screen, width, selected, show_gains)
            except curses.error:
                pass
            screen.refresh()
            key = screen.getch()
            if key == -1:
                curses.napms(30)
                continue
            try:
                if key in (ord("q"), 27):
                    return
                if key in (curses.KEY_UP, ord("k")):
                    selected = (selected - 1) % len(PARAMETER_NAMES)
                elif key in (curses.KEY_DOWN, ord("j")):
                    selected = (selected + 1) % len(PARAMETER_NAMES)
                elif key in (ord("+"), ord("="), curses.KEY_RIGHT):
                    self.edit_delta(PARAMETER_NAMES[selected], 1)
                elif key in (ord("-"), curses.KEY_LEFT):
                    self.edit_delta(PARAMETER_NAMES[selected], -1)
                elif key == ord("e"):
                    self._edit_value(screen, PARAMETER_NAMES[selected])
                elif key == ord("r"):
                    self.refresh()
                elif key == ord("l"):
                    self.load_profile()
                elif key == ord("s"):
                    self.save_profile()
                elif key == ord("g"):
                    show_gains = not show_gains
            except RuntimeError as error:
                self._message = str(error)

    def _edit_value(self, screen, name: str) -> None:
        height, _ = screen.getmaxyx()
        curses.echo()
        curses.curs_set(1)
        screen.nodelay(False)
        screen.addstr(height - 2, 0, f"{name} = ")
        raw = screen.getstr(height - 2, len(name) + 3, 30).decode("ascii")
        screen.nodelay(True)
        curses.noecho()
        curses.curs_set(0)
        try:
            self.set_values({name: float(raw)})
        except ValueError:
            self._message = "Enter a finite decimal number."

    def _draw(self, screen, width: int, selected: int, show_gains: bool) -> None:
        result = self._config.calculate()
        maximum_pole = max(abs(pole) for pole in result.poles)
        screen.addstr(0, 0, f"LQR Tuner: {self._tuner_node}  max |pole|={maximum_pole:.6f}")
        screen.addstr(1, 0, "Up/down: select  +/-: adjust  e: edit  r: refresh  l/s: profile  g: gains  q: quit")
        if show_gains:
            for row, (name, value) in enumerate(gain_parameters(result).items(), start=3):
                screen.addstr(row, 0, f"{name:36} {value: .8g}")
        else:
            for row, name in enumerate(PARAMETER_NAMES, start=3):
                marker = ">" if row - 3 == selected else " "
                screen.addstr(row, 0, f"{marker} {name:42} {self._config.values[name]: .9g}")
            screen.addstr(22, 0, PARAMETER_DESCRIPTIONS[PARAMETER_NAMES[selected]][:width - 1])
        height, _ = screen.getmaxyx()
        screen.addstr(height - 1, 0, self._message[:width - 1])


def _arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Interactive terminal UI for /lqr_tuner.")
    parser.add_argument("--tuner-node", default="/lqr_tuner", help="LQR tuner ROS node name.")
    parser.add_argument("--profile", type=Path, help="Profile used by the load/save keys.")
    return parser.parse_args()


def main() -> None:
    args = _arguments()
    rclpy.init(args=None)
    node = LqrTui(args.tuner_node, args.profile)
    try:
        curses.wrapper(node.run)
    finally:
        node.destroy_node()
        rclpy.shutdown()
