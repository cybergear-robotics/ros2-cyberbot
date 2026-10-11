import yaml

import pytest

from cyberbot_mcu.tuning import TuningConfig, load_profile, save_profile


def test_default_tuning_config_calculates_stable_candidate():
    result = TuningConfig.defaults().calculate()

    assert result.gains.shape == (2, 6)
    assert max(abs(pole) for pole in result.poles) < 1.0


def test_profile_round_trip_preserves_all_inputs(tmp_path):
    path = tmp_path / "candidate.yaml"
    expected = TuningConfig.defaults().with_updates({
        "model.body_servo_time_constant_s": 0.35,
        "cost.q.wheel_pitch": 200.0,
    })

    save_profile(path, expected)
    actual = load_profile(path)

    assert actual == expected
    assert set(yaml.safe_load(path.read_text(encoding="ascii"))["parameters"]) == {
        "model.rotational_damping_nm_s_per_rad",
        "model.body_servo_time_constant_s",
        "cost.q.wheel_position",
        "cost.q.wheel_pitch",
        "cost.q.wheel_velocity",
        "cost.q.wheel_pitch_rate",
        "cost.q.body_offset",
        "cost.q.body_offset_rate",
        "cost.r.wheel_torque",
        "cost.r.body_offset_rate",
    }


def test_profile_rejects_unknown_parameter(tmp_path):
    path = tmp_path / "invalid.yaml"
    path.write_text("parameters:\n  not.a.parameter: 1.0\n", encoding="ascii")

    with pytest.raises(ValueError, match="unknown LQR tuning parameter"):
        load_profile(path)


def test_tuning_profile_rejects_fixed_physical_parameter(tmp_path):
    path = tmp_path / "fixed.yaml"
    path.write_text("parameters:\n  solver.sample_period_s: 0.01\n", encoding="ascii")

    with pytest.raises(ValueError, match="profile changes fixed parameter"):
        load_profile(path, allowed_parameters=("cost.q.wheel_pitch",))
