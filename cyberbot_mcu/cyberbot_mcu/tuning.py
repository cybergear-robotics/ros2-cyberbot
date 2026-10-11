"""Configuration and profile helpers for interactive LQR tuning."""

from dataclasses import dataclass, replace
from pathlib import Path
from typing import Mapping

import yaml

from .lqr import (
    DEFAULT_Q_DIAGONAL,
    DEFAULT_R_DIAGONAL,
    DEFAULT_SAMPLE_PERIOD_S,
    LqrModel,
    LqrResult,
    RobotInertia,
    calculate_discrete_lqr,
)


PARAMETER_DEFAULTS = {
    "model.body_mass_kg": 1.76333,
    "model.body_pitch_inertia_kg_m2": 0.00813179,
    "model.wheel_mass_kg": 2.00438,
    "model.com_height_above_axle_m": 0.12510979,
    "model.wheel_radius_m": 0.085,
    "model.rotational_damping_nm_s_per_rad": 0.05,
    "model.body_servo_time_constant_s": 0.30,
    "model.gravity_mps2": 9.81,
    "solver.sample_period_s": DEFAULT_SAMPLE_PERIOD_S,
    "cost.q.wheel_position": DEFAULT_Q_DIAGONAL[0],
    "cost.q.wheel_pitch": DEFAULT_Q_DIAGONAL[1],
    "cost.q.wheel_velocity": DEFAULT_Q_DIAGONAL[2],
    "cost.q.wheel_pitch_rate": DEFAULT_Q_DIAGONAL[3],
    "cost.q.body_offset": DEFAULT_Q_DIAGONAL[4],
    "cost.q.body_offset_rate": DEFAULT_Q_DIAGONAL[5],
    "cost.r.wheel_torque": DEFAULT_R_DIAGONAL[0],
    "cost.r.body_offset_rate": DEFAULT_R_DIAGONAL[1],
}

PARAMETER_DESCRIPTIONS = {
    "model.body_mass_kg": "Rigid base mass used by the planar model in kg.",
    "model.body_pitch_inertia_kg_m2": "Base pitch inertia about its center of mass in kg m^2.",
    "model.wheel_mass_kg": "Combined mass of both wheel links in kg.",
    "model.com_height_above_axle_m": "Neutral center-of-mass height above the wheel axle in m.",
    "model.wheel_radius_m": "Effective rolling radius in m.",
    "model.rotational_damping_nm_s_per_rad": "Effective wheel rotational damping in Nm s/rad.",
    "model.body_servo_time_constant_s": "First-order body-offset servo time constant in s.",
    "model.gravity_mps2": "Gravity used by the model in m/s^2.",
    "solver.sample_period_s": "Actual LQR control period in s.",
    "cost.q.wheel_position": "Q weight for wheel position.",
    "cost.q.wheel_pitch": "Q weight for pitch.",
    "cost.q.wheel_velocity": "Q weight for wheel velocity.",
    "cost.q.wheel_pitch_rate": "Q weight for pitch rate.",
    "cost.q.body_offset": "Q weight for body offset.",
    "cost.q.body_offset_rate": "Q weight for body-offset rate.",
    "cost.r.wheel_torque": "R weight for per-wheel torque.",
    "cost.r.body_offset_rate": "R weight for requested body-offset rate.",
}

Q_PARAMETER_NAMES = tuple(name for name in PARAMETER_DEFAULTS if name.startswith("cost.q."))
R_PARAMETER_NAMES = tuple(name for name in PARAMETER_DEFAULTS if name.startswith("cost.r."))
FIXED_PARAMETER_NAMES = (
    "model.body_mass_kg",
    "model.body_pitch_inertia_kg_m2",
    "model.wheel_mass_kg",
    "model.com_height_above_axle_m",
    "model.wheel_radius_m",
    "model.gravity_mps2",
    "solver.sample_period_s",
)
TUNABLE_PARAMETER_NAMES = tuple(
    name for name in PARAMETER_DEFAULTS if name not in FIXED_PARAMETER_NAMES
)


@dataclass(frozen=True)
class TuningConfig:
    """Every independent input to the discrete LQR calculation."""

    values: dict[str, float]

    @classmethod
    def defaults(cls) -> "TuningConfig":
        return cls(dict(PARAMETER_DEFAULTS))

    def with_updates(self, updates: Mapping[str, float]) -> "TuningConfig":
        values = dict(self.values)
        for name, value in updates.items():
            if name not in PARAMETER_DEFAULTS:
                raise ValueError(f"unknown LQR tuning parameter: {name}")
            if not isinstance(value, (float, int)):
                raise ValueError(f"{name} must be numeric")
            values[name] = float(value)
        return replace(self, values=values)

    def model(self) -> LqrModel:
        values = self.values
        return LqrModel(
            robot=RobotInertia(
                values["model.body_mass_kg"],
                values["model.body_pitch_inertia_kg_m2"],
                values["model.wheel_mass_kg"],
            ),
            com_height_above_axle_m=values["model.com_height_above_axle_m"],
            wheel_radius_m=values["model.wheel_radius_m"],
            rotational_damping_nm_s_per_rad=values["model.rotational_damping_nm_s_per_rad"],
            body_servo_time_constant_s=values["model.body_servo_time_constant_s"],
            gravity_mps2=values["model.gravity_mps2"],
        )

    def calculate(self) -> LqrResult:
        return calculate_discrete_lqr(
            self.model(),
            self.values["solver.sample_period_s"],
            tuple(self.values[name] for name in Q_PARAMETER_NAMES),
            tuple(self.values[name] for name in R_PARAMETER_NAMES),
        )


def load_profile(
    path: Path,
    defaults: TuningConfig | None = None,
    allowed_parameters: tuple[str, ...] = tuple(PARAMETER_DEFAULTS),
) -> TuningConfig:
    """Load a strict, human-editable YAML tuning profile."""
    with path.open(encoding="ascii") as input_file:
        document = yaml.safe_load(input_file)
    if not isinstance(document, dict) or not isinstance(document.get("parameters"), dict):
        raise ValueError("profile must contain a 'parameters' mapping")
    unknown_parameters = set(document["parameters"]) - set(PARAMETER_DEFAULTS)
    if unknown_parameters:
        raise ValueError(f"unknown LQR tuning parameter: {sorted(unknown_parameters)[0]}")
    fixed_parameters = set(document["parameters"]) - set(allowed_parameters)
    if fixed_parameters:
        raise ValueError(f"profile changes fixed parameter: {sorted(fixed_parameters)[0]}")
    return (defaults or TuningConfig.defaults()).with_updates(document["parameters"])


def save_profile(
    path: Path,
    config: TuningConfig,
    parameter_names: tuple[str, ...] = TUNABLE_PARAMETER_NAMES,
) -> None:
    """Store tunable inputs only; gains and physical constants remain fixed."""
    with path.open("w", encoding="ascii") as output_file:
        yaml.safe_dump(
            {"parameters": {name: config.values[name] for name in parameter_names}},
            output_file,
            sort_keys=False,
        )
