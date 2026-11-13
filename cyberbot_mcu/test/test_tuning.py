import yaml

import pytest

from cyberbot_mcu.tuning import TuningConfig, load_profile, save_profile


def test_default_tuning_config_calculates_stable_candidate():
    result = TuningConfig.defaults().calculate()

    assert result.gains.shape == (4, 12)
    assert max(abs(pole) for pole in result.poles) < 1.0


def test_profile_round_trip_preserves_all_inputs(tmp_path):
    path = tmp_path / "candidate.yaml"
    expected = TuningConfig.defaults().with_updates({
        "model.body_servo_time_constant_s": 0.35,
        "cost.q.pitch": 200.0,
        "balance_pitch_rad": -0.02,
    })

    path = save_profile(path, expected)
    actual = load_profile(path)

    assert actual == expected
    assert set(yaml.safe_load(path.read_text(encoding="ascii"))["parameters"]) == {
        "model.rotational_damping_nm_s_per_rad",
        "model.body_servo_time_constant_s",
        "model.roll_support_stiffness_nm_per_rad",
        "model.roll_support_damping_nm_s_per_rad",
        "balance_pitch_rad",
        "cost.q.body_position", "cost.q.pitch", "cost.q.body_velocity",
        "cost.q.pitch_rate", "cost.q.mean_offset", "cost.q.mean_offset_rate",
        "cost.q.yaw", "cost.q.yaw_rate", "cost.q.roll", "cost.q.roll_rate",
        "cost.q.differential_height", "cost.q.differential_height_rate",
        "cost.r.torque_mean", "cost.r.torque_differential",
        "cost.r.offset_mean", "cost.r.height_differential",
    }


def test_profile_saves_new_versions_without_overwriting(tmp_path, monkeypatch):
    from datetime import datetime
    from cyberbot_mcu import tuning

    class Clock:
        @staticmethod
        def now():
            return datetime(2026, 10, 17, 14, 30, 25)

    monkeypatch.setattr(tuning, "datetime", Clock)
    path = tmp_path / "candidate.yaml"
    path.write_text("original\n", encoding="ascii")
    initial = TuningConfig.defaults()
    updated = initial.with_updates({"cost.q.pitch": 200.0})

    first = save_profile(path, initial)
    second = save_profile(path, updated)

    assert first.name == "candidate_v001_20261017_143025.yaml"
    assert second.name == "candidate_v002_20261017_143025.yaml"
    assert path.read_text(encoding="ascii") == "original\n"
    assert load_profile(first) == initial
    assert load_profile(second) == updated


def test_tui_saves_using_original_base_and_loads_latest_snapshot(tmp_path):
    from types import SimpleNamespace
    from cyberbot_mcu.tui import LqrTui

    base = tmp_path / "candidate.yaml"
    ui = SimpleNamespace(_profile=base, _save_base=base, _config=TuningConfig.defaults())
    LqrTui.save_profile(ui)
    first = ui._profile
    LqrTui.save_profile(ui)

    assert first.name.startswith("candidate_v001_")
    assert ui._profile.name.startswith("candidate_v002_")
    assert ui._save_base == base
    assert str(ui._profile) in ui._message
    loaded = []
    ui.set_values = loaded.append
    LqrTui.load_profile(ui)
    assert loaded[0]["cost.q.pitch"] == ui._config.values["cost.q.pitch"]


def test_profile_rejects_unknown_parameter(tmp_path):
    path = tmp_path / "invalid.yaml"
    path.write_text("parameters:\n  not.a.parameter: 1.0\n", encoding="ascii")

    with pytest.raises(ValueError, match="unknown LQR tuning parameter"):
        load_profile(path)


def test_tuning_profile_rejects_fixed_physical_parameter(tmp_path):
    path = tmp_path / "fixed.yaml"
    path.write_text("parameters:\n  solver.sample_period_s: 0.01\n", encoding="ascii")

    with pytest.raises(ValueError, match="profile changes fixed parameter"):
        load_profile(path, allowed_parameters=("cost.q.pitch",))


@pytest.mark.parametrize("trim", [-0.09, 0.09, float("nan"), float("inf")])
def test_balance_pitch_rejects_unsafe_values(trim):
    with pytest.raises(ValueError, match="balance_pitch_rad"):
        TuningConfig.defaults().with_updates({"balance_pitch_rad": trim})


def test_manual_pitch_changes_reference_not_gains():
    import numpy as np

    initial = TuningConfig.defaults()
    trimmed = initial.with_updates({"balance_pitch_rad": -0.02})
    np.testing.assert_array_equal(initial.calculate().gains, trimmed.calculate().gains)


def test_tuner_accepts_signed_pitch_and_tui_uses_tenth_degree_steps():
    import math
    from cyberbot_mcu.tuner import _descriptor
    from cyberbot_mcu.tui import LINEAR_STEPS

    limits = _descriptor("balance_pitch_rad").floating_point_range[0]
    assert limits.from_value == pytest.approx(-math.radians(5))
    assert limits.to_value == pytest.approx(math.radians(5))
    assert LINEAR_STEPS["balance_pitch_rad"] == pytest.approx(math.radians(0.1))


def test_configurator_report_contains_pitch_and_height_model():
    from pathlib import Path
    from cyberbot_mcu.configure import _report
    from cyberbot_mcu.lqr import DEFAULT_Q_DIAGONAL, DEFAULT_R_DIAGONAL, DEFAULT_SAMPLE_PERIOD_S

    config = TuningConfig.defaults().with_updates({"balance_pitch_rad": -0.02})
    report = _report(Path("robot.sdf"), config.model(), config.calculate(), DEFAULT_SAMPLE_PERIOD_S,
                     DEFAULT_Q_DIAGONAL, DEFAULT_R_DIAGONAL, config.values["balance_pitch_rad"])
    assert report["balance_pitch_rad"] == -0.02
    assert "roll_support_stiffness_nm_per_rad" in report["model"]
    assert "lqr.k.height_differential.differential_height" in report["gains"]
    assert report["sample_period_s"] == pytest.approx(1 / 225)
    assert report["state_names"][0:4:2] == ["body_position", "body_velocity"]
    assert report["model"]["neutral_base_height_above_axle_m"] == pytest.approx(0.01630079)
    assert len(report["input_names"]) == 4
    assert len(report["gains"]) == 48
    assert len(report["velocity_settling_reduced_poles"]) == 11
    assert all(abs(complex(pole["real"], pole["imag"])) < 1
               for pole in report["velocity_settling_reduced_poles"])


@pytest.mark.parametrize("name", ["cost.q.forward_position", "cost.q.forward_velocity",
                                 "lqr.k.torque_mean.forward_position",
                                 "lqr.k.torque_mean.forward_velocity"])
def test_profile_rejects_old_wheel_contract_even_with_new_names(tmp_path, name):
    path = tmp_path / "legacy.yaml"
    path.write_text(yaml.safe_dump({"parameters": {
        "cost.q.body_position": 42.0, name: 10.0,
    }}), encoding="ascii")
    with pytest.raises(ValueError, match="unknown LQR tuning parameter"):
        load_profile(path)
    with pytest.raises(ValueError, match="unknown LQR tuning parameter"):
        TuningConfig.defaults().with_updates({name: 10.0})


def test_tuner_period_is_read_only():
    from cyberbot_mcu.tuner import _descriptor

    assert _descriptor("solver.sample_period_s").read_only


@pytest.mark.parametrize("mcu_period", [None, 0.05])
def test_configurator_refuses_wrong_period_before_any_write(monkeypatch, mcu_period):
    from types import SimpleNamespace
    from cyberbot_mcu import configure
    from cyberbot_mcu.lqr import DEFAULT_SAMPLE_PERIOD_S

    class Client:
        def wait_for_services(self, timeout_sec):
            return True

        def get_parameters(self, names):
            assert names == ["lqr.sample_period_s"]
            value = SimpleNamespace(type=0 if mcu_period is None else 3, double_value=mcu_period)
            return SimpleNamespace(result=lambda: SimpleNamespace(values=[value]))

        def set_parameters(self, parameters):
            pytest.fail("must not write gains to incompatible firmware")

    monkeypatch.setattr(configure, "AsyncParameterClient", lambda node, target: Client())
    monkeypatch.setattr(configure.rclpy, "spin_until_future_complete", lambda *args, **kwargs: None)
    with pytest.raises(RuntimeError):
        configure._apply_gains(None, "/mcu", {}, DEFAULT_SAMPLE_PERIOD_S)


@pytest.mark.parametrize("height", [7, 24, 40])
@pytest.mark.parametrize("last_parameter", [False, True])
def test_tui_description_does_not_overlap_parameter_list(height, last_parameter):
    from types import SimpleNamespace
    from cyberbot_mcu.tui import LqrTui, PARAMETER_NAMES
    from cyberbot_mcu.tuning import PARAMETER_DESCRIPTIONS

    selected = len(PARAMETER_NAMES) - 1 if last_parameter else 0

    class Screen:
        def __init__(self):
            self.lines = {}

        def getmaxyx(self):
            return height, 100

        def addstr(self, row, column, text):
            assert 0 <= row < height
            assert column == 0 and len(text) < 100
            assert row not in self.lines, f"row {row} overwritten"
            self.lines[row] = text

    ui = SimpleNamespace(_config=TuningConfig.defaults(), _tuner_node="/lqr_tuner", _message="ready")
    screen = Screen()
    LqrTui._draw(ui, screen, 100, selected, False)
    assert screen.lines[height - 3] == PARAMETER_DESCRIPTIONS[PARAMETER_NAMES[selected]][:99]
    assert screen.lines[height - 1] == "ready"
    selected_lines = [text for text in screen.lines.values() if text.startswith("> ")]
    assert len(selected_lines) == 1
    assert PARAMETER_NAMES[selected] in selected_lines[0]
