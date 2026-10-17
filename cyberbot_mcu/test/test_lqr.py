from pathlib import Path

import numpy as np
import pytest

from cyberbot_mcu.lqr import (
    DEFAULT_SAMPLE_PERIOD_S,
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
    assert list(parameters)[:2] == ["lqr.k.torque_mean.forward_position", "lqr.k.torque_mean.pitch"]
    assert np.max(np.abs(result.poles)) < 1.0
    assert all(np.isfinite(value) for value in parameters.values())


def test_lqr_rejects_invalid_cost_dimensions():
    model = LqrModel(RobotInertia(1.0, 0.01, 0.01, 0.01, 1.0, 1.0, 0.1, 0.1))

    with pytest.raises(ValueError, match="Q needs 12"):
        calculate_discrete_lqr(model, 0.05, (1.0,), (1.0, 1.0))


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
