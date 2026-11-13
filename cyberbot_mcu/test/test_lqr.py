from pathlib import Path

import numpy as np
import pytest

from cyberbot_mcu.lqr import (
    DEFAULT_SAMPLE_PERIOD_S,
    DEFAULT_Q_DIAGONAL,
    DEFAULT_R_DIAGONAL,
    GAIN_NAMES,
    INPUT_NAMES,
    NEUTRAL_BASE_HEIGHT_ABOVE_AXLE_M,
    STATE_NAMES,
    LqrModel,
    RobotInertia,
    calculate_discrete_lqr,
    controller_parameters,
    continuous_state_space,
    gain_parameters,
    parse_robot_inertia,
    validate_mcu_sample_period,
)


SDF_PATH = Path(__file__).parent / "data" / "robot.sdf"


def test_parse_robot_inertia_includes_each_linkage_and_wheel():
    robot = parse_robot_inertia(SDF_PATH)

    assert robot.body_mass_kg == pytest.approx(1.76333)
    assert robot.body_pitch_inertia_kg_m2 == pytest.approx(0.00813179)
    assert robot.left_wheel_mass_kg == pytest.approx(1.00219)
    assert robot.right_wheel_mass_kg == pytest.approx(1.00219)
    assert robot.left_linkage_mass_kg == pytest.approx(0.722)
    assert robot.right_linkage_mass_kg == pytest.approx(0.722)


def test_discrete_lqr_is_stable_and_maps_all_mcu_parameters():
    model = LqrModel(RobotInertia(1.76333, 0.00813179, 0.0141043, 0.0181699,
                                  1.00219, 1.00219, 0.722, 0.722))
    result = calculate_discrete_lqr(model, DEFAULT_SAMPLE_PERIOD_S)
    parameters = gain_parameters(result)

    assert result.gains.shape == (4, 12)
    assert len(parameters) == 48
    assert list(parameters)[:2] == ["lqr.k.torque_mean.body_position", "lqr.k.torque_mean.pitch"]
    assert STATE_NAMES[2] == "body_velocity"
    assert set(parameters) == {f"lqr.k.{u}.{s}" for u in INPUT_NAMES for s in STATE_NAMES}
    assert not any("forward_" in name for name in GAIN_NAMES)
    assert np.max(np.abs(result.poles)) < 1.0
    assert all(np.isfinite(value) for value in parameters.values())


def test_lqr_rejects_invalid_cost_dimensions():
    model = LqrModel(RobotInertia(1.0, 0.01, 0.01, 0.01, 1.0, 1.0, 0.1, 0.1))

    with pytest.raises(ValueError, match="Q needs 12"):
        calculate_discrete_lqr(model, 0.05, (1.0,), (1.0, 1.0))


def test_base_transform_preserves_original_wheel_dynamics_and_input_coupling():
    model = LqrModel(parse_robot_inertia(SDF_PATH))
    robot = model.robot
    mass = robot.body_mass_kg + robot.left_linkage_mass_kg + robot.right_linkage_mass_kg
    wheels = robot.left_wheel_mass_kg + robot.right_wheel_mass_kg
    h = model.com_height_above_axle_m
    inertia = robot.body_pitch_inertia_kg_m2 + mass * h**2
    damping = model.rotational_damping_nm_s_per_rad / model.wheel_radius_m**2
    denominator = wheels * mass * h**2 + inertia * (wheels + mass)
    old_a = np.zeros((6, 6))
    old_b = np.zeros((6, 4))
    old_a[0, 2] = old_a[1, 3] = old_a[4, 5] = 1.0
    old_a[2, 1] = mass**2 * model.gravity_mps2 * h**2 / denominator
    old_a[2, 2] = -damping * (mass * h**2 + inertia) / denominator
    old_a[3, 1] = mass * model.gravity_mps2 * h * (wheels + mass) / denominator
    old_a[3, 2] = -mass * h * damping / denominator
    old_a[3, 4] = -mass * model.gravity_mps2 / inertia
    old_a[5, 5] = -1 / model.body_servo_time_constant_s
    old_b[2, 0] = (mass * h**2 + inertia) * 2 / (denominator * model.wheel_radius_m)
    old_b[3, 0] = mass * h * 2 / (denominator * model.wheel_radius_m)
    old_b[5, 2] = 1 / model.body_servo_time_constant_s
    transform = np.eye(6)
    transform[0, 1] = transform[2, 3] = -0.01630079
    transform[0, 4] = transform[2, 5] = 1.0
    a, b = continuous_state_space(model)
    np.testing.assert_allclose(a[:6, :6], transform @ old_a @ np.linalg.inv(transform), atol=1e-14)
    np.testing.assert_allclose(b[:6], transform @ old_b, atol=1e-14)
    np.testing.assert_allclose(a[0], np.eye(12)[2], atol=1e-14)
    assert b[2, 2] == pytest.approx(1 / model.body_servo_time_constant_s)
    assert NEUTRAL_BASE_HEIGHT_ABOVE_AXLE_M == pytest.approx(0.01630079)


def test_diagonal_body_cost_matches_coupled_wheel_cost_and_optimal_feedback():
    from scipy.linalg import solve_discrete_are

    model = LqrModel(parse_robot_inertia(SDF_PATH))
    result = calculate_discrete_lqr(model, DEFAULT_SAMPLE_PERIOD_S)
    transform = np.eye(12)
    transform[0, 1] = transform[2, 3] = -NEUTRAL_BASE_HEIGHT_ABOVE_AXLE_M
    transform[0, 4] = transform[2, 5] = 1.0
    inverse = np.linalg.inv(transform)
    q_body = np.diag(DEFAULT_Q_DIAGONAL)
    q_wheel = transform.T @ q_body @ transform
    # An offset-only wheel state has nonzero base displacement as well.
    wheel_state = np.eye(12)[4]
    body_state = transform @ wheel_state
    assert body_state @ q_body @ body_state == pytest.approx(DEFAULT_Q_DIAGONAL[0] + DEFAULT_Q_DIAGONAL[4])
    assert q_wheel[0, 4] == DEFAULT_Q_DIAGONAL[0]
    ad_wheel = inverse @ result.ad @ transform
    bd_wheel = inverse @ result.bd
    r = np.diag(DEFAULT_R_DIAGONAL)
    p = solve_discrete_are(ad_wheel, bd_wheel, q_wheel, r)
    k_wheel = np.linalg.solve(r + bd_wheel.T @ p @ bd_wheel, bd_wheel.T @ p @ ad_wheel)
    np.testing.assert_allclose(result.gains @ transform, k_wheel, rtol=1e-8, atol=1e-9)
    state = np.array([0.03, 0.02, 0.01, -0.01, 0.005, 0.002, 0.02, 0.01, -0.02, 0.01, 0.002, -0.001])
    initial_norm = np.linalg.norm(state)
    for _ in range(10000):
        state = (result.ad - result.bd @ result.gains) @ state
    assert np.linalg.norm(state) < initial_norm * 1e-4


def test_base_transform_is_jacobian_of_physical_forward_projection():
    h = NEUTRAL_BASE_HEIGHT_ABOVE_AXLE_M
    step = 1e-6
    # p = s + offset*cos(theta) - H*sin(theta), physical forward = model -X.
    def projection(s, theta, offset):
        return s + offset * np.cos(theta) - h * np.sin(theta)

    assert (projection(0, step, 0) - projection(0, -step, 0)) / (2 * step) == pytest.approx(-h)
    assert (projection(0, 0, step) - projection(0, 0, -step)) / (2 * step) == pytest.approx(1)


@pytest.mark.parametrize("period", [DEFAULT_SAMPLE_PERIOD_S, 0.05])
def test_velocity_settling_has_one_translation_pole_and_eleven_stable_poles(period):
    result = calculate_discrete_lqr(LqrModel(parse_robot_inertia(SDF_PATH)), period)
    gains = result.gains.copy()
    gains[:, 0] = 0
    closed_loop = result.ad - result.bd @ gains
    np.testing.assert_allclose(closed_loop[1:, 0], 0, atol=1e-14)
    assert closed_loop[0, 0] == pytest.approx(1)
    assert result.velocity_poles.shape == (11,)
    np.testing.assert_allclose(np.sort_complex(result.velocity_poles),
                               np.sort_complex(np.linalg.eigvals(closed_loop[1:, 1:])))
    assert max(abs(result.velocity_poles)) < 1
    assert sum(abs(np.linalg.eigvals(closed_loop) - 1) < 1e-9) == 1


def test_settling_after_disturbance_stops_without_returning_to_old_holding_position():
    result = calculate_discrete_lqr(LqrModel(parse_robot_inertia(SDF_PATH)), DEFAULT_SAMPLE_PERIOD_S)
    gains = result.gains.copy()
    gains[:, 0] = 0  # Runtime supplies zero position error outside HOLDING.
    closed_loop = result.ad - result.bd @ gains
    state = np.zeros(12)
    state[1] = 0.02  # Idealized pitch disturbance at the old holding position.
    shifted = state.copy()
    shifted[0] = 0.3
    for _ in range(15000):
        state = closed_loop @ state
        shifted = closed_loop @ shifted
    assert np.linalg.norm(state[1:]) < 1e-7
    assert abs(state[0]) > 1e-4  # Stops at a new position, not the old zero.
    np.testing.assert_allclose(shifted[1:], state[1:], atol=1e-12)
    assert shifted[0] - state[0] == pytest.approx(0.3)
    np.testing.assert_allclose(closed_loop @ state, state, atol=1e-8)


@pytest.mark.parametrize("unstable_pole", [1.0, 1.01, float("nan")])
def test_custom_cost_candidate_rejected_if_reduced_mode_is_unstable(monkeypatch, unstable_pole):
    from cyberbot_mcu import lqr

    original_eigvals = lqr.eigvals
    checked_shapes = []

    def injected_reduced_instability(matrix):
        checked_shapes.append(matrix.shape)
        poles = original_eigvals(matrix)
        if matrix.shape == (11, 11):
            poles[0] = unstable_pole
        else:
            assert max(abs(poles)) < 1  # HOLDING passes; only the reduced check rejects.
        return poles

    monkeypatch.setattr(lqr, "eigvals", injected_reduced_instability)
    q = (42.0, *DEFAULT_Q_DIAGONAL[1:])
    with pytest.raises(ValueError, match="velocity/settling.*11 non-position states"):
        calculate_discrete_lqr(LqrModel(parse_robot_inertia(SDF_PATH)), DEFAULT_SAMPLE_PERIOD_S, q)
    assert checked_shapes == [(12, 12), (11, 11)]


def test_supported_roll_tracks_right_up_differential_height():
    model = LqrModel(parse_robot_inertia(SDF_PATH))
    a, b = continuous_state_space(model)
    assert a[9, 8] < 0  # Both wheels support the body, not a lateral inverted pendulum.
    assert a[9, 9] < 0
    assert a[9, 10] > 0
    assert a[9, 10] / -a[9, 8] == pytest.approx(2 / model.wheel_track_m)
    assert b[11, 3] > 0
    assert b[5, 3] == 0  # Roll never commands differential fore-aft motion.
    result = calculate_discrete_lqr(model, 0.05)
    state = np.zeros(12)
    state[8] = 0.02
    closed_loop = result.ad - result.bd @ result.gains
    for _ in range(200):
        state = closed_loop @ state
    assert np.linalg.norm(state) < 1e-4
    parameters = controller_parameters(result, -0.02)
    assert len(parameters) == 49
    assert parameters["balance_pitch_rad"] == -0.02
    assert "lqr.k.height_differential.differential_height" in parameters


def test_controller_rejects_unsafe_pitch_reference():
    result = calculate_discrete_lqr(LqrModel(parse_robot_inertia(SDF_PATH)), 0.05)
    with pytest.raises(ValueError, match="balance_pitch_rad"):
        controller_parameters(result, 0.1)


def test_default_sample_period_matches_nominal_imu_rate():
    assert DEFAULT_SAMPLE_PERIOD_S == pytest.approx(1 / 225)
    model = LqrModel(parse_robot_inertia(SDF_PATH))
    fast = calculate_discrete_lqr(model, DEFAULT_SAMPLE_PERIOD_S)
    old = calculate_discrete_lqr(model, 0.05)
    assert not np.allclose(fast.gains, old.gains)
    assert np.max(np.abs(fast.poles)) < 1


@pytest.mark.parametrize("period", [1 / 225, 2 / 225, 3 / 225, 4 / 225, 5 / 225])
def test_period_check_accepts_matching_imu_dividers(period):
    validate_mcu_sample_period(period, period)


@pytest.mark.parametrize("period", [0.05, 0.005, 0, float("nan"), float("inf")])
def test_period_check_rejects_incompatible_firmware(period):
    with pytest.raises(ValueError, match="does not match"):
        validate_mcu_sample_period(period, DEFAULT_SAMPLE_PERIOD_S)
