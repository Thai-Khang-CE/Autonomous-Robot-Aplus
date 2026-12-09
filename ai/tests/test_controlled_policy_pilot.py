"""Separate pilot authorization must not loosen the original smoke contract."""
import ast
import hashlib
import math
from pathlib import Path
import sys

import pytest

from robot_aplus_rl.bounded_motion import (
    MAX_CONTROLLED_POLICY_PILOT_WINDOW_S,
    bounded_motion_window_is_valid,
    controlled_policy_pilot_is_valid,
)


def pilot_fields():
    return dict(
        is_policy_controlled=True,
        is_benchmark_navigation=True,
        is_navigation_episode=False,
        has_external_abort_guard=True,
        pulse_duration_s=0.0,
        max_linear_mps=0.02,
        max_angular_radps=0.04,
    )


@pytest.mark.parametrize("duration", [1.0, 1.5, 2.5])
def test_explicit_pilot_is_valid_without_changing_smoke_limit(duration):
    assert controlled_policy_pilot_is_valid(duration, **pilot_fields())
    assert not bounded_motion_window_is_valid(duration, policy_controlled=True)


@pytest.mark.parametrize("duration", [
    -1.0, 0.0, 0.8, 2.500001, math.nan, math.inf, -math.inf,
    True, False, None, "1.5", 10**1000,
])
def test_pilot_rejects_invalid_or_unauthorized_duration(duration):
    assert not controlled_policy_pilot_is_valid(duration, **pilot_fields())


@pytest.mark.parametrize("change", [
    {"is_policy_controlled": False},
    {"is_benchmark_navigation": False},
    {"is_navigation_episode": True},
    {"has_external_abort_guard": False},
    {"has_external_abort_guard": 1},
    {"pulse_duration_s": 0.5},
    {"pulse_duration_s": False},
    {"max_linear_mps": 0.020001},
    {"max_linear_mps": 0.0},
    {"max_linear_mps": math.nan},
    {"max_angular_radps": 0.040001},
    {"max_angular_radps": 0.0},
    {"max_angular_radps": math.inf},
])
def test_pilot_requires_existing_guard_mode_and_verified_motion_envelope(change):
    assert not controlled_policy_pilot_is_valid(1.5, **(pilot_fields() | change))


def test_pilot_stays_inside_existing_controller_deadline_and_spatial_bounds():
    source = Path(__file__).resolve().parents[1] / "src/robot_aplus_rl/ros_command_supervisor.py"
    tree = ast.parse(source.read_text())
    lead = next(ast.literal_eval(node.value) for node in tree.body
                if isinstance(node, ast.Assign)
                and any(isinstance(target, ast.Name) and target.id == "SCHEDULED_STOP_MAX_LEAD_NS"
                        for target in node.targets))
    assert MAX_CONTROLLED_POLICY_PILOT_WINDOW_S * 1e9 < lead
    assert 0.02 * MAX_CONTROLLED_POLICY_PILOT_WINDOW_S < 0.09
    assert 0.04 * MAX_CONTROLLED_POLICY_PILOT_WINDOW_S < 0.12


@pytest.fixture
def runner():
    pytest.importorskip("rclpy")
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
    from verify_stage_c_navigation_prearm import run
    return run


class UntouchedOutput:
    def resolve(self):
        raise AssertionError("reached output boundary")


@pytest.mark.parametrize("changes", [
    {"policy_pilot_window_s": 0.8},
    {"policy_pilot_window_s": 2.500001},
    {"policy_pilot_window_s": True},
    {"exercise_external_abort_guard": False},
    {"benchmark_navigation": False},
    {"navigation_episode": True},
    {"pulse_duration_s": 0.5},
    {"policy_max_linear_mps": 0.03},
])
def test_actual_runner_rejects_invalid_pilot_before_output_or_ros_start(runner, tmp_path, changes):
    fields = dict(
        algorithm="sac", policy_pilot_window_s=1.5,
        benchmark_navigation=True, exercise_external_abort_guard=True,
    ) | changes
    with pytest.raises(ValueError):
        runner(tmp_path / "absent.yaml", "fixture", UntouchedOutput(), **fields)


@pytest.mark.parametrize("duration", [1.5, 2.5])
def test_actual_runner_accepts_explicit_pilot_input_without_starting_ros(runner, tmp_path, duration):
    checkpoint = tmp_path / "input_validation_only.zip"
    payload = b"input-validation-only; no policy deserialization is reached"
    checkpoint.write_bytes(payload)
    with pytest.raises(AssertionError, match="reached output boundary"):
        runner(
            tmp_path / "absent.yaml", "fixture", UntouchedOutput(),
            algorithm="sac", checkpoint=checkpoint,
            expected_sha256=hashlib.sha256(payload).hexdigest(),
            benchmark_navigation=True, exercise_external_abort_guard=True,
            policy_pilot_window_s=duration,
        )
    assert checkpoint.read_bytes() == payload
