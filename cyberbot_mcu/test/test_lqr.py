from pathlib import Path

import numpy as np
import pytest

from cyberbot_mcu.lqr import (
    LqrModel,
    RobotInertia,
    calculate_discrete_lqr,
    gain_parameters,
    parse_robot_inertia,
)


SDF_PATH = Path(__file__).parent / "data" / "robot.sdf"


def test_parse_robot_inertia_uses_base_and_wheels_only():
    robot = parse_robot_inertia(SDF_PATH)

    assert robot.body_mass_kg == pytest.approx(1.76333)
    assert robot.body_pitch_inertia_kg_m2 == pytest.approx(0.00813179)
    assert robot.wheel_mass_kg == pytest.approx(2.00438)


def test_discrete_lqr_is_stable_and_maps_all_mcu_parameters():
    model = LqrModel(RobotInertia(1.76333, 0.00813179, 2.00438))
    result = calculate_discrete_lqr(model, 0.05)
    parameters = gain_parameters(result)

    assert result.gains.shape == (2, 6)
    assert len(parameters) == 12
    assert list(parameters)[:2] == ["lqr.k.wheel_position", "lqr.k.wheel_pitch"]
    assert np.max(np.abs(result.poles)) < 1.0
    assert all(np.isfinite(value) for value in parameters.values())


def test_lqr_rejects_invalid_cost_dimensions():
    model = LqrModel(RobotInertia(1.0, 0.01, 2.0))

    with pytest.raises(ValueError, match="Q needs six"):
        calculate_discrete_lqr(model, 0.05, (1.0,), (1.0, 1.0))
