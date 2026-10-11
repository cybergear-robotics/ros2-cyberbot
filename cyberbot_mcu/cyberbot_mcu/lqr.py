"""Build and solve the discrete LQR model used by the MCU.

The controller state is ``x = [wheel_position, pitch, wheel_velocity,
pitch_rate, body_offset, body_offset_rate]``. Its inputs are the torque for
each wheel and the commanded body-offset rate. The first input is applied to
two wheels, while the second input is represented as a first-order body-servo
lag so that it matches the MCU's leg-position control path.

The linearized equations are formed in :func:`continuous_state_space` and
then discretized at the MCU control period in :func:`calculate_discrete_lqr`.
The resulting two rows of K implement ``u = -Kx``, exactly as evaluated in
the MCU. Gain order is explicit in ``GAIN_NAMES`` because the MCU parameter
server accepts twelve scalar parameters rather than a matrix.
"""

from dataclasses import dataclass
from pathlib import Path
import math
import xml.etree.ElementTree as ET

import numpy as np
from scipy.linalg import eigvals, solve_discrete_are
from scipy.signal import cont2discrete


GAIN_NAMES = (
    "lqr.k.wheel_position",
    "lqr.k.wheel_pitch",
    "lqr.k.wheel_velocity",
    "lqr.k.wheel_pitch_rate",
    "lqr.k.wheel_body_offset",
    "lqr.k.wheel_body_offset_rate",
    "lqr.k.body_position",
    "lqr.k.body_pitch",
    "lqr.k.body_velocity",
    "lqr.k.body_pitch_rate",
    "lqr.k.body_offset",
    "lqr.k.body_offset_rate",
)

DEFAULT_Q_DIAGONAL = (10.0, 150.0, 10.0, 20.0, 20.0, 5.0)
DEFAULT_R_DIAGONAL = (10.0, 100.0)
DEFAULT_SAMPLE_PERIOD_S = 0.05


@dataclass(frozen=True)
class RobotInertia:
    """Physical values extracted from the robot SDF."""

    body_mass_kg: float
    body_pitch_inertia_kg_m2: float
    wheel_mass_kg: float


@dataclass(frozen=True)
class LqrModel:
    """Physical and actuator values not fully represented by the SDF.

    ``RobotInertia`` comes from the CAD-exported SDF. COM height, wheel
    radius, damping, and servo lag are runtime or firmware properties and
    stay configurable until their authoritative sources are in the robot SDF.
    """
    robot: RobotInertia
    com_height_above_axle_m: float = 0.12510979
    wheel_radius_m: float = 0.085
    rotational_damping_nm_s_per_rad: float = 0.05
    body_servo_time_constant_s: float = 0.30
    gravity_mps2: float = 9.81


@dataclass(frozen=True)
class LqrResult:
    gains: np.ndarray
    poles: np.ndarray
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


def parse_robot_inertia(sdf_path: Path) -> RobotInertia:
    """Read the model quantities used by the planar balance approximation.

    The body is the rigid ``base`` link only. Moving legs and linkages are
    deliberately excluded because including them needs a pose-dependent
    inertia model. The two wheel links are summed because the plant models
    their shared translation and commands equal torque to both.
    """
    root = ET.parse(sdf_path).getroot()
    base_inertial = _link_inertial(root, "base")
    inertia = base_inertial.find("inertia")
    if inertia is None:
        raise ValueError("link 'base' has no inertia element")

    # The MCU derives pitch rate from the IMU y gyro component, so Iyy is the
    # matching body inertia. The SDF inertia is expressed about the base COM.
    body_pitch_inertia = _required_float(inertia, "iyy", "base inertia")
    body_mass = _required_float(base_inertial, "mass", "base")
    wheel_mass = sum(
        _required_float(_link_inertial(root, name), "mass", name)
        for name in ("wheel", "wheel_2")
    )
    return RobotInertia(body_mass, body_pitch_inertia, wheel_mass)


def _validate_model(model: LqrModel) -> None:
    values = (
        model.robot.body_mass_kg,
        model.robot.body_pitch_inertia_kg_m2,
        model.robot.wheel_mass_kg,
        model.com_height_above_axle_m,
        model.wheel_radius_m,
        model.rotational_damping_nm_s_per_rad,
        model.body_servo_time_constant_s,
        model.gravity_mps2,
    )
    if not all(math.isfinite(value) and value > 0.0 for value in values):
        raise ValueError("all model values must be finite and positive")


def continuous_state_space(model: LqrModel) -> tuple[np.ndarray, np.ndarray]:
    """Build the continuous plant ``xdot = A x + B u`` used for LQR.

    The first four states are the wheeled-inverted-pendulum model. ``I_axle``
    moves the SDF COM inertia to the wheel axle via the parallel axis theorem.
    Rotational wheel damping is converted to linear damping at the tire
    contact point. The last two states model the body servo response.
    """
    _validate_model(model)
    body_mass = model.robot.body_mass_kg
    wheel_mass = model.robot.wheel_mass_kg
    com_height = model.com_height_above_axle_m
    inertia_axle = model.robot.body_pitch_inertia_kg_m2 + body_mass * com_height**2
    damping = model.rotational_damping_nm_s_per_rad / model.wheel_radius_m**2
    denominator = (
        wheel_mass * body_mass * com_height**2
        + inertia_axle * (wheel_mass + body_mass)
    )

    a21 = body_mass**2 * model.gravity_mps2 * com_height**2 / denominator
    a31 = body_mass * model.gravity_mps2 * com_height * (wheel_mass + body_mass) / denominator
    a22 = -damping * (body_mass * com_height**2 + inertia_axle) / denominator
    a32 = -body_mass * com_height * damping / denominator
    b_wheel_position = (body_mass * com_height**2 + inertia_axle) / denominator
    b_wheel_pitch = body_mass * com_height / denominator
    b_body_pitch = -body_mass * model.gravity_mps2 / inertia_axle

    # Rows 0/1 integrate wheel position and pitch. Rows 2/3 contain their
    # coupled acceleration dynamics. Rows 4/5 are the body-servo model.
    a = np.array([
        [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
        [0.0, a21, a22, 0.0, 0.0, 0.0],
        [0.0, a31, a32, 0.0, b_body_pitch, 0.0],
        [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        [0.0, 0.0, 0.0, 0.0, 0.0, -1.0 / model.body_servo_time_constant_s],
    ])
    # Torque is per wheel; both equal wheel torques produce 2*tau/r force.
    # The second input is the requested body-offset rate.
    b = np.array([
        [0.0, 0.0],
        [0.0, 0.0],
        [b_wheel_position * 2.0 / model.wheel_radius_m, 0.0],
        [b_wheel_pitch * 2.0 / model.wheel_radius_m, 0.0],
        [0.0, 0.0],
        [0.0, 1.0 / model.body_servo_time_constant_s],
    ])
    return a, b


def calculate_discrete_lqr(
    model: LqrModel,
    sample_period_s: float,
    q_diagonal: tuple[float, ...] = DEFAULT_Q_DIAGONAL,
    r_diagonal: tuple[float, ...] = DEFAULT_R_DIAGONAL,
) -> LqrResult:
    """Discretize the plant and solve the infinite-horizon discrete LQR.

    ``cont2discrete`` produces zero-order-hold matrices for the MCU period.
    The discrete Riccati equation is required because the MCU applies gains
    once per control cycle. Closed-loop poles are checked against the unit
    circle before gains can be sent to the MCU.
    """
    if not math.isfinite(sample_period_s) or sample_period_s <= 0.0:
        raise ValueError("sample period must be finite and positive")
    if len(q_diagonal) != 6 or len(r_diagonal) != 2:
        raise ValueError("Q needs six and R needs two positive diagonal values")
    if not all(math.isfinite(value) and value > 0.0 for value in (*q_diagonal, *r_diagonal)):
        raise ValueError("Q and R values must be finite and positive")

    a, b = continuous_state_space(model)
    ad, bd, _, _, _ = cont2discrete(
        (a, b, np.eye(a.shape[0]), np.zeros((a.shape[0], b.shape[1]))), sample_period_s
    )
    q = np.diag(q_diagonal)
    r = np.diag(r_diagonal)
    # P solves the DARE. This form returns K for the convention u = -Kx.
    p = solve_discrete_are(ad, bd, q, r)
    gains = np.linalg.solve(bd.T @ p @ bd + r, bd.T @ p @ ad)
    poles = eigvals(ad - bd @ gains)
    if not np.all(np.isfinite(gains)) or not np.all(np.isfinite(poles)):
        raise ValueError("LQR calculation produced non-finite values")
    if np.max(np.abs(poles)) >= 1.0:
        raise ValueError("calculated closed-loop system is not asymptotically stable")
    return LqrResult(gains=gains, poles=poles, ad=ad, bd=bd)


def gain_parameters(result: LqrResult) -> dict[str, float]:
    """Flatten K row-major into the MCU's fixed twelve-parameter contract.

    The first row controls wheel torque, the second body-offset rate; each
    row follows the state order documented in this module.
    """
    if result.gains.shape != (2, 6):
        raise ValueError("expected a two-by-six LQR gain matrix")
    values = result.gains.reshape(-1)
    return {name: float(value) for name, value in zip(GAIN_NAMES, values, strict=True)}
