import math

import pytest

from robot_aplus_rl.nav2_command_adapter import nav2_clock_wait_decision, nav2_command_rejection_reason


def _validate(**overrides):
    values = {
        "linear_x": 0.04,
        "linear_y": 0.0,
        "linear_z": 0.0,
        "angular_x": 0.0,
        "angular_y": 0.0,
        "angular_z": -0.08,
        "frame_id": "base_footprint",
        "source_sim_ns": 2_000_000_000,
        "current_sim_ns": 2_050_000_000,
        "epoch_started_sim_ns": 1_000_000_000,
        "clock_received_wall_s": 10.0,
        "now_wall_s": 10.02,
        "max_linear_mps": 0.05,
        "max_angular_radps": 0.1,
    }
    values.update(overrides)
    return nav2_command_rejection_reason(**values)


def test_accepts_fresh_planar_command_in_current_epoch():
    assert _validate() is None


@pytest.mark.parametrize("value", [math.nan, math.inf, -math.inf])
def test_rejects_non_finite_velocity(value):
    assert _validate(linear_x=value) == "non_finite_command"


def test_rejects_non_planar_component():
    assert _validate(linear_y=0.001) == "non_planar_command"


def test_rejects_unsupported_frame():
    assert _validate(frame_id="map") == "unsupported_command_frame"


def test_rejects_reverse_and_out_of_envelope_commands():
    assert _validate(linear_x=-0.001) == "command_outside_benchmark_envelope"
    assert _validate(angular_z=0.100001) == "command_outside_benchmark_envelope"


def test_rejects_stale_source_sim_time_even_if_callback_is_recent():
    assert _validate(current_sim_ns=2_300_000_001) == "source_command_stale"


def test_rejects_previous_epoch_command():
    assert _validate(epoch_started_sim_ns=2_000_000_001) == "command_from_previous_simulation_epoch"


def test_rejects_missing_or_stale_clock():
    assert _validate(current_sim_ns=None) == "simulation_clock_not_ready"
    assert _validate(clock_received_wall_s=None) == "simulation_clock_not_observed"
    assert _validate(now_wall_s=10.301) == "simulation_clock_stale"


def test_rejects_future_source_stamp_beyond_clock_tolerance():
    assert _validate(source_sim_ns=2_050_003_000) == "source_stamp_in_future"


def test_observed_nav2_clock_race_waits_for_clock_and_never_accepts_early():
    kwargs = dict(source_sim_ns=32_660_000_000, source_epoch=0, observed_epoch=0,
                  received_wall_s=1.0)
    assert nav2_clock_wait_decision(**kwargs, observed_sim_ns=32_654_000_000, now_wall_s=1.0) == "wait"
    assert nav2_clock_wait_decision(**kwargs, observed_sim_ns=32_660_000_000, now_wall_s=1.013) == "revalidate"
    assert nav2_clock_wait_decision(**kwargs, observed_sim_ns=32_660_000_000, now_wall_s=1.051) == "reject"
    assert nav2_clock_wait_decision(**kwargs, observed_sim_ns=32_630_000_000, now_wall_s=1.0) == "reject"
    kwargs["observed_epoch"] = 1
    assert nav2_clock_wait_decision(**kwargs, observed_sim_ns=32_660_000_000, now_wall_s=1.013) == "reject"
