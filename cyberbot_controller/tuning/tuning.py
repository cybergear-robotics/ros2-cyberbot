"""Configuration and profile helpers for interactive LQR tuning."""

from dataclasses import dataclass, replace
from datetime import datetime
from pathlib import Path
from typing import Mapping
import math

import yaml

from .lqr import (
    DEFAULT_Q_DIAGONAL,
    DEFAULT_R_DIAGONAL,
    DEFAULT_SAMPLE_PERIOD_S,
    BALANCE_PITCH_LIMIT_RAD,
    INPUT_NAMES,
    LqrModel,
    LqrResult,
    RobotInertia,
    STATE_NAMES,
    calculate_discrete_lqr,
)


PARAMETER_DEFAULTS = {
    "model.body_mass_kg": 1.76333,
    "model.body_pitch_inertia_kg_m2": 0.00813179,
    "model.body_roll_inertia_kg_m2": 0.0141043,
    "model.body_yaw_inertia_kg_m2": 0.0181699,
    "model.left_wheel_mass_kg": 1.00219,
    "model.right_wheel_mass_kg": 1.00219,
    "model.left_linkage_mass_kg": 0.722,
    "model.right_linkage_mass_kg": 0.722,
    "model.com_height_above_axle_m": 0.12510979,
    "model.wheel_radius_m": 0.085,
    "model.wheel_track_m": 0.40,
    "model.rotational_damping_nm_s_per_rad": 0.05,
    "model.body_servo_time_constant_s": 0.30,
    "model.roll_support_stiffness_nm_per_rad": 8.0,
    "model.roll_support_damping_nm_s_per_rad": 0.8,
    "balance_pitch_rad": 0.0,
    "balance_offset_m": 0.0,
    "model.gravity_mps2": 9.81,
    "solver.sample_period_s": DEFAULT_SAMPLE_PERIOD_S,
    **{f"cost.q.{name}": value for name, value in zip(STATE_NAMES, DEFAULT_Q_DIAGONAL)},
    **{f"cost.r.{name}": value for name, value in zip(INPUT_NAMES, DEFAULT_R_DIAGONAL)},
}

PARAMETER_DESCRIPTIONS = {
    "model.body_mass_kg": "Rigid base mass used by the planar model in kg.",
    "model.body_pitch_inertia_kg_m2": "Base pitch inertia about its center of mass in kg m^2.",
    "model.body_roll_inertia_kg_m2": "Base roll inertia in kg m^2.",
    "model.body_yaw_inertia_kg_m2": "Base yaw inertia in kg m^2.",
    "model.left_wheel_mass_kg": "Left wheel mass in kg.",
    "model.right_wheel_mass_kg": "Right wheel mass in kg.",
    "model.left_linkage_mass_kg": "Neutral-pose left linkage mass in kg.",
    "model.right_linkage_mass_kg": "Neutral-pose right linkage mass in kg.",
    "model.com_height_above_axle_m": "Neutral center-of-mass height above the wheel axle in m.",
    "model.wheel_radius_m": "Effective rolling radius in m.",
    "model.wheel_track_m": "Lateral distance between wheel contact points in m.",
    "model.rotational_damping_nm_s_per_rad": "Effective wheel rotational damping in Nm s/rad.",
    "model.body_servo_time_constant_s": "First-order body-offset servo time constant in s.",
    "model.roll_support_stiffness_nm_per_rad": "Identified net roll support stiffness in Nm/rad.",
    "model.roll_support_damping_nm_s_per_rad": "Identified roll support damping in Nm s/rad.",
    "balance_pitch_rad": "Manual balance pitch reference in rad; +/-5 degrees, MCU accepts manual changes in IDLE or RUNNING.",
    "balance_offset_m": "Common fore/aft reference in m, in the controller's logical coordinates.",
    "model.gravity_mps2": "Gravity used by the model in m/s^2.",
    "solver.sample_period_s": "Nominal IMU-driven LQR period in s; fixed at tuner startup and checked against MCU.",
    **{f"cost.q.{name}": f"Q weight for {name.replace('_', ' ')}." for name in STATE_NAMES},
    "cost.q.body_position": "Q weight for saved base-origin holding-position error in m; zero error outside HOLDING, not integrated travel.",
    "cost.q.body_velocity": "Q weight for sagittal base-origin velocity error in m/s (not wheel velocity or CoM).",
    **{f"cost.r.{name}": f"R weight for {name.replace('_', ' ')}." for name in INPUT_NAMES},
}

Q_PARAMETER_NAMES = tuple(name for name in PARAMETER_DEFAULTS if name.startswith("cost.q."))
R_PARAMETER_NAMES = tuple(name for name in PARAMETER_DEFAULTS if name.startswith("cost.r."))
FIXED_PARAMETER_NAMES = (
    "model.body_mass_kg",
    "model.body_pitch_inertia_kg_m2",
    "model.body_roll_inertia_kg_m2",
    "model.body_yaw_inertia_kg_m2",
    "model.left_wheel_mass_kg",
    "model.right_wheel_mass_kg",
    "model.left_linkage_mass_kg",
    "model.right_linkage_mass_kg",
    "model.com_height_above_axle_m",
    "model.wheel_radius_m",
    "model.wheel_track_m",
    "model.gravity_mps2",
    "solver.sample_period_s",
)
ROS_CONTROLLER_TUNABLE_PARAMETER_NAMES = tuple(
    name for name in PARAMETER_DEFAULTS if name not in FIXED_PARAMETER_NAMES
)
# The micro-ROS parameter interface does not expose the offset reference.
TUNABLE_PARAMETER_NAMES = tuple(
    name for name in ROS_CONTROLLER_TUNABLE_PARAMETER_NAMES if name != "balance_offset_m"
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
            if name == "balance_pitch_rad" and (
                not math.isfinite(value) or abs(value) > BALANCE_PITCH_LIMIT_RAD
            ):
                raise ValueError("balance_pitch_rad must be finite and within +/-5 degrees")
            if name == "balance_offset_m" and (
                isinstance(value, bool) or abs(value) > 0.03 or not math.isfinite(value)
            ):
                raise ValueError("balance_offset_m must be finite and within +/-0.03 m")
            values[name] = float(value)
        return replace(self, values=values)

    def model(self) -> LqrModel:
        values = self.values
        return LqrModel(
            robot=RobotInertia(
                values["model.body_mass_kg"],
                values["model.body_pitch_inertia_kg_m2"],
                values["model.body_roll_inertia_kg_m2"],
                values["model.body_yaw_inertia_kg_m2"],
                values["model.left_wheel_mass_kg"],
                values["model.right_wheel_mass_kg"],
                values["model.left_linkage_mass_kg"],
                values["model.right_linkage_mass_kg"],
            ),
            com_height_above_axle_m=values["model.com_height_above_axle_m"],
            wheel_radius_m=values["model.wheel_radius_m"],
            wheel_track_m=values["model.wheel_track_m"],
            rotational_damping_nm_s_per_rad=values["model.rotational_damping_nm_s_per_rad"],
            body_servo_time_constant_s=values["model.body_servo_time_constant_s"],
            roll_support_stiffness_nm_per_rad=values["model.roll_support_stiffness_nm_per_rad"],
            roll_support_damping_nm_s_per_rad=values["model.roll_support_damping_nm_s_per_rad"],
            gravity_mps2=values["model.gravity_mps2"],
        )

    def calculate(self) -> LqrResult:
        return calculate_discrete_lqr(
            self.model(),
            self.values["solver.sample_period_s"],
            tuple(self.values[f"cost.q.{name}"] for name in STATE_NAMES),
            tuple(self.values[f"cost.r.{name}"] for name in INPUT_NAMES),
        )


def load_profile(
    path: Path,
    defaults: TuningConfig | None = None,
    allowed_parameters: tuple[str, ...] = FIXED_PARAMETER_NAMES + TUNABLE_PARAMETER_NAMES,
) -> TuningConfig:
    """Load a strict, human-editable YAML tuning profile."""
    with path.open(encoding="ascii") as input_file:
        document = yaml.safe_load(input_file)
    if not isinstance(document, dict) or not isinstance(document.get("parameters"), dict):
        raise ValueError("profile must contain a 'parameters' mapping")
    if "simulation" in document:
        raise ValueError("move simulation.balance_offset_m to parameters.balance_offset_m for the ROS controller")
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
) -> Path:
    """Store tunable inputs in a new versioned, timestamped profile."""
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    version = 1
    while True:
        if any(path.parent.glob(f"{path.stem}_v{version:03d}_*{path.suffix}")):
            version += 1
            continue
        destination = path.with_name(
            f"{path.stem}_v{version:03d}_{timestamp}{path.suffix}"
        )
        try:
            output_file = destination.open("x", encoding="ascii")
            break
        except FileExistsError:
            version += 1
    with output_file:
        yaml.safe_dump(
            {"parameters": {name: config.values[name] for name in parameter_names}},
            output_file,
            sort_keys=False,
        )
    return destination
