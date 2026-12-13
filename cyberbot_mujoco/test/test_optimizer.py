"""Objective-function regression tests without launching a simulation."""

from pathlib import Path
import runpy

import pytest

optimizer = runpy.run_path(Path(__file__).parents[1] / "tools/optimize_stationary")
metric_score = optimizer["metric_score"]
level_baseline = optimizer["level_baseline"]


def test_optimizer_keeps_level_reference_and_signed_offset_fixed(tmp_path):
    profile = tmp_path / "profile.yaml"
    profile.write_text("parameters: {balance_offset_m: -0.0088, cost.q.body_position: 150.0}\n")
    baseline, search = level_baseline(profile, ["cost.q.body_position"])
    assert baseline == {"balance_pitch_rad": 0.0, "balance_offset_m": -0.0088,
                        "cost.q.body_position": 150.0}
    assert search == {"cost.q.body_position": 150.0}
    with pytest.raises(ValueError, match="fixed at 0.0"):
        level_baseline(profile, ["balance_pitch_rad"])
    with pytest.raises(ValueError, match="not a stationary search variable"):
        level_baseline(profile, ["balance_offset_m"])
    profile.write_text("parameters: {balance_pitch_rad: 0.02}\n")
    with pytest.raises(ValueError, match="requires balance_pitch_rad: 0.0"):
        level_baseline(profile, ["cost.q.body_position"])


def metric():
    return {
        "disturbance_applied": True,
        "controller_state": "running",
        "path_length_m": 0.1,
        "final_displacement_m": 0.05,
        "settling_time_s": 0.5,
        "settled": True,
        "maximum_pitch_rad": 0.02,
        "maximum_roll_rad": 0.01,
        "pitch_rms_rad": 0.01,
        "roll_rms_rad": 0.005,
        "pitch_rate_rms_rad_s": 0.02,
        "roll_rate_rms_rad_s": 0.01,
        "maximum_pitch_rate_rad_s": 0.04,
        "maximum_roll_rate_rad_s": 0.02,
        "pitch_oscillation_count": 1,
        "roll_oscillation_count": 0,
    }


def test_wobble_is_penalized_even_with_identical_travel():
    quiet = metric()
    wobbling = dict(quiet, pitch_rms_rad=0.15, pitch_rate_rms_rad_s=1.0,
                    pitch_oscillation_count=12, settled=False)
    assert metric_score(wobbling) > metric_score(quiet) + 1.0


def test_unsafe_tilt_and_controller_failure_are_rejected():
    unsafe = dict(metric(), maximum_pitch_rad=0.3)
    failed = dict(metric(), controller_state="faulted")
    assert metric_score(unsafe) >= 1e6
    assert metric_score(failed) >= 1e6
