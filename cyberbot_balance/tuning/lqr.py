"""Build and solve the coupled discrete LQR model used by the MCU.

The model uses common and differential coordinates for the two wheels and
linkages.  This keeps pitch/forward balance coupled to yaw and roll instead of
running two incompatible copies of a planar controller.
"""

from dataclasses import dataclass
from pathlib import Path
import math
import xml.etree.ElementTree as ET

import numpy as np
from scipy.linalg import eigvals, solve_discrete_are
from scipy.signal import cont2discrete


STATE_NAMES = (
    "body_position", "pitch", "body_velocity", "pitch_rate",
    "mean_offset", "mean_offset_rate", "yaw", "yaw_rate", "roll",
    "roll_rate", "differential_height", "differential_height_rate",
)
INPUT_NAMES = ("torque_mean", "torque_differential", "offset_mean", "height_differential")
GAIN_NAMES = tuple(
    f"lqr.k.{input_name}.{state_name}"
    for input_name in INPUT_NAMES
    for state_name in STATE_NAMES
)

DEFAULT_Q_DIAGONAL = (10.0, 150.0, 10.0, 20.0, 20.0, 5.0, 8.0, 3.0, 180.0, 25.0, 30.0, 8.0)
DEFAULT_R_DIAGONAL = (10.0, 10.0, 100.0, 100.0)
# The MCU runs on each complete IMU sample, nominally 225 Hz (DMP divider 0).
DEFAULT_SAMPLE_PERIOD_S = 1.0 / 225.0
# Neutral base-frame origin above the axle, matching firmware geometry. This
# is NOT the CoM height: 0.108809 m is the attachment height above base;
# the SDF base CoM is at 0.102967 m above base.
NEUTRAL_BASE_HEIGHT_ABOVE_AXLE_M = 0.12510979 - 0.108809
BALANCE_PITCH_LIMIT_RAD = math.radians(5.0)


@dataclass(frozen=True)
class RobotInertia:
    """Mass and inertia values extracted from the robot SDF."""

    body_mass_kg: float
    body_pitch_inertia_kg_m2: float
    body_roll_inertia_kg_m2: float
    body_yaw_inertia_kg_m2: float
    left_wheel_mass_kg: float
    right_wheel_mass_kg: float
    left_linkage_mass_kg: float
    right_linkage_mass_kg: float


@dataclass(frozen=True)
class LqrModel:
    """Physical values for a neutral-pose, coupled robot linearization."""

    robot: RobotInertia
    com_height_above_axle_m: float = 0.12510979
    wheel_radius_m: float = 0.085
    wheel_track_m: float = 0.40
    rotational_damping_nm_s_per_rad: float = 0.05
    yaw_damping_nm_s_per_rad: float = 0.08
    body_servo_time_constant_s: float = 0.30
    roll_support_stiffness_nm_per_rad: float = 8.0
    roll_support_damping_nm_s_per_rad: float = 0.8
    gravity_mps2: float = 9.81


@dataclass(frozen=True)
class LqrResult:
    gains: np.ndarray
    poles: np.ndarray
    velocity_poles: np.ndarray
    ad: np.ndarray
    bd: np.ndarray


def _required_float(element: ET.Element, tag: str, context: str) -> float:
    value = element.findtext(tag)
    if value is None:
        raise ValueError(f"missing <{tag}> for {context}")
    try:
        result = float(value)
    except ValueError as error:
        raise ValueError(f"invalid <{tag}> for {context}: {value!r}") from error
    if not math.isfinite(result) or result <= 0.0:
        raise ValueError(f"<{tag}> for {context} must be finite and positive")
    return result


def _link_inertial(root: ET.Element, link_name: str) -> ET.Element:
    link = root.find(f".//link[@name='{link_name}']")
    if link is None:
        raise ValueError(f"SDF does not contain link {link_name!r}")
    inertial = link.find("inertial")
    if inertial is None:
        raise ValueError(f"link {link_name!r} has no inertial element")
    return inertial


def _link_mass(root: ET.Element, link_name: str) -> float:
    return _required_float(_link_inertial(root, link_name), "mass", link_name)


def parse_robot_inertia(sdf_path: Path) -> RobotInertia:
    """Read base, wheel, and moving linkage masses from the robot SDF.

    Linkage mass is evaluated at the neutral pose by the reduced model.  The
    gains must be recalculated for a changed neutral height.
    """
    root = ET.parse(sdf_path).getroot()
    base_inertial = _link_inertial(root, "base")
    inertia = base_inertial.find("inertia")
    if inertia is None:
        raise ValueError("link 'base' has no inertia element")
    left_linkage_mass = sum(_link_mass(root, name) for name in (
        "leg_top_other", "leg_bottom_other", "leg_top_motor", "linkage",
    ))
    right_linkage_mass = sum(_link_mass(root, name) for name in (
        "leg_top_other_2", "leg_bottom_other_2", "leg_top_motor_2", "linkage_2",
    ))
    return RobotInertia(
        body_mass_kg=_required_float(base_inertial, "mass", "base"),
        body_pitch_inertia_kg_m2=_required_float(inertia, "iyy", "base inertia"),
        body_roll_inertia_kg_m2=_required_float(inertia, "ixx", "base inertia"),
        body_yaw_inertia_kg_m2=_required_float(inertia, "izz", "base inertia"),
        left_wheel_mass_kg=_link_mass(root, "wheel"),
        right_wheel_mass_kg=_link_mass(root, "wheel_2"),
        left_linkage_mass_kg=left_linkage_mass,
        right_linkage_mass_kg=right_linkage_mass,
    )


def parse_robot_mjcf_inertia(mjcf_path: Path) -> RobotInertia:
    """Read the simulator's base, wheel, and linkage masses from exported MJCF."""
    root = ET.parse(mjcf_path).getroot()
    bodies = {body.get("name"): body for body in root.findall(".//body")}

    def inertial(name):
        body = bodies.get(name)
        value = body.find("inertial") if body is not None else None
        if value is None:
            raise ValueError(f"MJCF does not contain inertial body {name!r}")
        mass = float(value.get("mass", "nan"))
        if not math.isfinite(mass) or mass <= 0.0:
            raise ValueError(f"MJCF body {name!r} must have finite positive mass")
        return value, mass

    base, base_mass = inertial("base")
    inertia = [float(value) for value in base.get("fullinertia", "").split()]
    if len(inertia) != 6 or not all(math.isfinite(value) for value in inertia):
        raise ValueError("MJCF base inertial must define six finite fullinertia values")
    _, left_wheel_mass = inertial("cybergear_shaft_2")
    _, right_wheel_mass = inertial("cybergear_shaft")
    left_linkage_mass = sum(inertial(name)[1] for name in (
        "linkage_top_motor_2", "linkage_bottom_motor_2",
        "linkage_top_other_2", "linkage_bottom_other_2",
    ))
    right_linkage_mass = sum(inertial(name)[1] for name in (
        "linkage_top_motor", "linkage_bottom_motor",
        "linkage_top_other", "linkage_bottom_other",
    ))
    return RobotInertia(
        body_mass_kg=base_mass,
        body_pitch_inertia_kg_m2=inertia[1],
        body_roll_inertia_kg_m2=inertia[0],
        body_yaw_inertia_kg_m2=inertia[2],
        left_wheel_mass_kg=left_wheel_mass,
        right_wheel_mass_kg=right_wheel_mass,
        left_linkage_mass_kg=left_linkage_mass,
        right_linkage_mass_kg=right_linkage_mass,
    )


def _validate_model(model: LqrModel) -> None:
    values = (*model.robot.__dict__.values(), model.com_height_above_axle_m,
              model.wheel_radius_m, model.wheel_track_m,
              model.rotational_damping_nm_s_per_rad, model.yaw_damping_nm_s_per_rad,
              model.body_servo_time_constant_s, model.gravity_mps2,
              model.roll_support_stiffness_nm_per_rad,
              model.roll_support_damping_nm_s_per_rad)
    if not all(math.isfinite(value) and value > 0.0 for value in values):
        raise ValueError("all model values must be finite and positive")


def continuous_state_space(model: LqrModel) -> tuple[np.ndarray, np.ndarray]:
    """Build the neutral-pose coupled plant in base-origin coordinates.

    First construct the wheel-coordinate plant, then transform with z = T x:
    body_position = wheel_position - H_base * pitch + mean_offset,
    body_velocity = wheel_velocity - H_base * pitch_rate + mean_offset_rate.
    Physical forward is model -X; offset is axle +X relative to base.
    Exact projection: p = s + offset * cos(pitch) - H_base * sin(pitch).
    This is the neutral-pose linearization of firmware's exact geometry, not
    a CoM coordinate. The CoM height below is only a dynamics parameter.

    Mean torque controls the sagittal inverted pendulum. Differential torque
    controls yaw. Differential leg HEIGHT controls roll: positive height
    difference raises the right body attachment (positive body-y). The
    supported body rolls toward ``2 * differential_height / wheel_track``.
    Net support stiffness/damping approximate compliance at the neutral pose;
    they must be identified, not mistaken for CAD-derived dynamics.
    """
    _validate_model(model)
    robot = model.robot
    linkage_mass = robot.left_linkage_mass_kg + robot.right_linkage_mass_kg
    body_mass = robot.body_mass_kg + linkage_mass
    wheel_mass = robot.left_wheel_mass_kg + robot.right_wheel_mass_kg
    height = model.com_height_above_axle_m
    pitch_inertia = robot.body_pitch_inertia_kg_m2 + body_mass * height ** 2
    damping = model.rotational_damping_nm_s_per_rad / model.wheel_radius_m ** 2
    denominator = wheel_mass * body_mass * height ** 2 + pitch_inertia * (wheel_mass + body_mass)

    a = np.zeros((len(STATE_NAMES), len(STATE_NAMES)))
    b = np.zeros((len(STATE_NAMES), len(INPUT_NAMES)))
    a[0, 2] = 1.0
    a[1, 3] = 1.0
    a[2, 1] = body_mass ** 2 * model.gravity_mps2 * height ** 2 / denominator
    a[2, 2] = -damping * (body_mass * height ** 2 + pitch_inertia) / denominator
    a[3, 1] = body_mass * model.gravity_mps2 * height * (wheel_mass + body_mass) / denominator
    a[3, 2] = -body_mass * height * damping / denominator
    a[3, 4] = -body_mass * model.gravity_mps2 / pitch_inertia
    b[2, 0] = (body_mass * height ** 2 + pitch_inertia) * 2.0 / (denominator * model.wheel_radius_m)
    b[3, 0] = body_mass * height * 2.0 / (denominator * model.wheel_radius_m)

    a[4, 5] = 1.0
    a[5, 5] = -1.0 / model.body_servo_time_constant_s
    b[5, 2] = 1.0 / model.body_servo_time_constant_s

    a[6, 7] = 1.0
    yaw_inertia = robot.body_yaw_inertia_kg_m2 + body_mass * (model.wheel_track_m * 0.5) ** 2
    a[7, 7] = -model.yaw_damping_nm_s_per_rad / yaw_inertia
    b[7, 1] = model.wheel_track_m / (model.wheel_radius_m * yaw_inertia)

    a[8, 9] = 1.0
    roll_inertia = robot.body_roll_inertia_kg_m2 + body_mass * height ** 2
    a[9, 8] = -model.roll_support_stiffness_nm_per_rad / roll_inertia
    a[9, 9] = -model.roll_support_damping_nm_s_per_rad / roll_inertia
    a[9, 10] = 2.0 * model.roll_support_stiffness_nm_per_rad / (model.wheel_track_m * roll_inertia)
    a[10, 11] = 1.0
    a[11, 11] = -1.0 / model.body_servo_time_constant_s
    b[11, 3] = 1.0 / model.body_servo_time_constant_s
    transform = np.eye(len(STATE_NAMES))
    transform[0, 1] = -NEUTRAL_BASE_HEIGHT_ABOVE_AXLE_M
    transform[0, 4] = 1.0
    transform[2, 3] = -NEUTRAL_BASE_HEIGHT_ABOVE_AXLE_M
    transform[2, 5] = 1.0
    return transform @ a @ np.linalg.inv(transform), transform @ b


def calculate_discrete_lqr(model: LqrModel, sample_period_s: float,
                           q_diagonal: tuple[float, ...] = DEFAULT_Q_DIAGONAL,
                           r_diagonal: tuple[float, ...] = DEFAULT_R_DIAGONAL) -> LqrResult:
    """Solve the DARE with Q diagonal in the new base-origin coordinates."""
    if not math.isfinite(sample_period_s) or sample_period_s <= 0.0:
        raise ValueError("sample period must be finite and positive")
    if len(q_diagonal) != len(STATE_NAMES) or len(r_diagonal) != len(INPUT_NAMES):
        raise ValueError(f"Q needs {len(STATE_NAMES)} and R needs {len(INPUT_NAMES)} positive diagonal values")
    if not all(math.isfinite(value) and value > 0.0 for value in (*q_diagonal, *r_diagonal)):
        raise ValueError("Q and R values must be finite and positive")
    a, b = continuous_state_space(model)
    ad, bd, _, _, _ = cont2discrete((a, b, np.eye(a.shape[0]), np.zeros((a.shape[0], b.shape[1]))), sample_period_s)
    p = solve_discrete_are(ad, bd, np.diag(q_diagonal), np.diag(r_diagonal))
    gains = np.linalg.solve(bd.T @ p @ bd + np.diag(r_diagonal), bd.T @ p @ ad)
    poles = eigvals(ad - bd @ gains)
    if not np.all(np.isfinite(gains)) or not np.all(np.isfinite(poles)):
        raise ValueError("LQR calculation produced non-finite values")
    if np.max(np.abs(poles)) >= 1.0:
        raise ValueError("calculated HOLDING closed-loop system is not asymptotically stable")
    # Runtime suppresses position error in velocity/settling mode. Position
    # cannot drive the other states, so exclude its intentional unit pole.
    velocity_poles = eigvals(ad[1:, 1:] - bd[1:, :] @ gains[:, 1:])
    if not np.all(np.isfinite(velocity_poles)) or np.max(np.abs(velocity_poles)) >= 1.0:
        raise ValueError(
            "calculated velocity/settling closed-loop system is not asymptotically "
            "stable in its 11 non-position states (position feedback disabled)"
        )
    return LqrResult(gains=gains, poles=poles, velocity_poles=velocity_poles, ad=ad, bd=bd)


def gain_parameters(result: LqrResult) -> dict[str, float]:
    """Flatten the coupled gain matrix into the MCU parameter contract."""
    expected_shape = (len(INPUT_NAMES), len(STATE_NAMES))
    if result.gains.shape != expected_shape:
        raise ValueError(f"expected a {expected_shape[0]}-by-{expected_shape[1]} LQR gain matrix")
    return {name: float(value) for name, value in zip(GAIN_NAMES, result.gains.reshape(-1), strict=True)}


def controller_parameters(result: LqrResult, balance_pitch_rad: float) -> dict[str, float]:
    """Send a complete gain set plus the bounded manual balance reference."""
    if not math.isfinite(balance_pitch_rad) or abs(balance_pitch_rad) > BALANCE_PITCH_LIMIT_RAD:
        raise ValueError("balance_pitch_rad must be finite and within +/-5 degrees")
    return {**gain_parameters(result), "balance_pitch_rad": float(balance_pitch_rad)}


def validate_mcu_sample_period(mcu_period_s: float, solver_period_s: float) -> None:
    """Reject a gain transfer if the firmware's nominal IMU period differs."""
    if (not math.isfinite(mcu_period_s) or mcu_period_s <= 0.0
            or not math.isfinite(solver_period_s) or solver_period_s <= 0.0
            or not math.isclose(mcu_period_s, solver_period_s, rel_tol=0.0, abs_tol=1e-9)):
        raise ValueError(
            f"MCU sample period {mcu_period_s!r} s does not match solver period {solver_period_s!r} s"
        )
