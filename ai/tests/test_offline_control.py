from dataclasses import replace
import math
from pathlib import Path
from unittest.mock import Mock
from xml.etree import ElementTree

import numpy as np
import pytest

from robot_aplus_rl.offline_control import (
    ControlLimits,
    DecisionReason,
    OfflineInputs,
    OfflinePolicyAdapter,
    SensorStamp,
    Velocity,
)
from robot_aplus_rl.scan_observation import LaserScan, PlanarGoal, PlanarPose


def make_inputs(sim_time, wall_time):
    stamp = SensorStamp(sim_time, wall_time)
    return OfflineInputs(
        LaserScan("lidar_link", (2.0,) * 360, -math.pi, math.tau / 359, 0.08, 10.0),
        stamp,
        PlanarPose("odom", 0.0, 0.0, 0.0),
        stamp,
        PlanarGoal("odom", 4.0, 0.0),
    )


def tick(adapter, sim_time, wall_time=None):
    wall_time = sim_time + 10 if wall_time is None else wall_time
    return adapter.tick(
        make_inputs(sim_time, wall_time), sim_time=sim_time, monotonic_time=wall_time
    )


def assert_stopped(decision, reason):
    assert decision.reason == reason
    assert decision.velocity == Velocity()


def test_default_limits_match_gazebo_diff_drive():
    repo = Path(__file__).resolve().parents[2]
    xacro = repo / "src/robot_aplus_simulation/urdf/simulation.urdf.xacro"
    plugin = ElementTree.parse(xacro).find(".//plugin[@filename='gz-sim-diff-drive-system']")
    assert plugin is not None
    limits = ControlLimits()
    for quantity in ("linear_velocity", "angular_velocity", "linear_acceleration", "angular_acceleration"):
        maximum = getattr(limits, f"max_{quantity}")
        assert float(plugin.findtext(f"max_{quantity}")) == maximum
        assert float(plugin.findtext(f"min_{quantity}")) == -maximum


def test_synthetic_pipeline_caps_and_slews_without_mutating_policy(cfg):
    policy = Mock()
    policy.predict.return_value = np.array([1.0, -1.0], dtype=np.float32)
    adapter = OfflinePolicyAdapter(policy, cfg)
    assert_stopped(tick(adapter, 1.0), DecisionReason.ARMING)
    policy.predict.assert_not_called()

    first = tick(adapter, 1.2)
    assert first.reason == DecisionReason.APPLIED
    assert first.policy_velocity == Velocity(0.35, -1.5)
    assert first.limited_target == Velocity(0.25, -0.7)
    assert first.velocity.linear == pytest.approx(0.024)
    assert first.velocity.angular == pytest.approx(-0.12)
    observation = policy.predict.call_args.args[0]
    np.testing.assert_allclose(
        observation, [2 / 3.5] * 8 + [4 / cfg.world_diagonal, 0.0, 1.0], rtol=1e-7
    )
    assert observation.dtype == np.float32

    prior = first.velocity
    for i in range(2, 14):
        latest = tick(adapter, 1 + i * 0.2)
        assert latest.reason == DecisionReason.APPLIED
        assert abs(latest.velocity.linear - prior.linear) <= 0.024 + 1e-9
        assert abs(latest.velocity.angular - prior.angular) <= 0.12 + 1e-9
        prior = latest.velocity
    assert prior == Velocity(0.25, -0.7)

    policy.predict.return_value = np.array([-1.0, 1.0])
    braking = tick(adapter, 3.8)
    assert braking.velocity.linear == pytest.approx(0.226)
    assert braking.velocity.angular == pytest.approx(-0.58)


@pytest.mark.parametrize("action", [[1.0], [[1.0, 0.0]], [np.nan, 0.0], [0.0, np.inf], [1j, 0]])
def test_invalid_action_stops_after_a_nonzero_command(cfg, action):
    policy = Mock()
    policy.predict.return_value = [1.0, 0.0]
    adapter = OfflinePolicyAdapter(policy, cfg)
    tick(adapter, 1.0)
    assert tick(adapter, 1.2).velocity.linear > 0.0
    policy.predict.return_value = action
    assert_stopped(tick(adapter, 1.4), DecisionReason.INVALID_ACTION)
    policy.predict.return_value = [1.0, 0.0]
    assert tick(adapter, 1.6).velocity.linear == pytest.approx(0.024)


def test_policy_exception_missing_input_and_goal_stop(cfg):
    policy = Mock()
    policy.predict.side_effect = RuntimeError("predict failed")
    adapter = OfflinePolicyAdapter(policy, cfg)
    tick(adapter, 1.0)
    assert_stopped(tick(adapter, 1.2), DecisionReason.POLICY_ERROR)
    assert_stopped(
        adapter.tick(None, sim_time=1.4, monotonic_time=11.4), DecisionReason.NO_INPUT
    )
    inputs = replace(make_inputs(1.6, 11.6), goal=PlanarGoal("odom", 0.2, 0))
    assert_stopped(
        adapter.tick(inputs, sim_time=1.6, monotonic_time=11.6), DecisionReason.GOAL_REACHED
    )
    assert policy.predict.call_count == 1


def test_tighter_goal_approach_keeps_policy_active_inside_episode_success_radius(cfg):
    policy = Mock()
    policy.predict.return_value = np.array([1.0, 0.0], dtype=np.float32)
    adapter = OfflinePolicyAdapter(policy, cfg, goal_approach_tolerance_m=0.15)
    assert_stopped(tick(adapter, 1.0), DecisionReason.ARMING)
    inputs = replace(make_inputs(1.2, 11.2), goal=PlanarGoal("odom", 0.20, 0.0))
    decision = adapter.tick(inputs, sim_time=1.2, monotonic_time=11.2)
    assert decision.reason == DecisionReason.APPLIED
    assert decision.velocity.linear > 0.0
    assert policy.predict.call_count == 1


@pytest.mark.parametrize("tolerance", [0.0, -0.1, 0.3, math.nan, True])
def test_goal_approach_tolerance_must_be_positive_and_stricter_than_task_radius(cfg, tolerance):
    with pytest.raises(ValueError, match="goal approach tolerance"):
        OfflinePolicyAdapter(Mock(), cfg, goal_approach_tolerance_m=tolerance)


@pytest.mark.parametrize(
    "stamp, reason",
    [
        (SensorStamp(0.89, 11.2), DecisionReason.STALE_INPUT),
        (SensorStamp(1.2, 10.89), DecisionReason.STALE_INPUT),
        (SensorStamp(1.21, 11.2), DecisionReason.INVALID_STAMP),
        (SensorStamp(1.2, 11.21), DecisionReason.INVALID_STAMP),
        (SensorStamp(float("nan"), 11.2), DecisionReason.INVALID_STAMP),
        (SensorStamp(1.04, 11.2), DecisionReason.UNSYNCHRONIZED_INPUT),
    ],
)
def test_watchdog_checks_sensor_stamps_before_inference(cfg, stamp, reason):
    policy = Mock()
    adapter = OfflinePolicyAdapter(policy, cfg)
    tick(adapter, 1.0)
    inputs = replace(make_inputs(1.2, 11.2), scan_stamp=stamp)
    assert_stopped(adapter.tick(inputs, sim_time=1.2, monotonic_time=11.2), reason)
    policy.predict.assert_not_called()


def test_regressed_sensor_stamp_is_rejected_even_if_fresh(cfg):
    policy = Mock()
    policy.predict.return_value = [1.0, 0.0]
    adapter = OfflinePolicyAdapter(policy, cfg)
    tick(adapter, 1.0)
    tick(adapter, 1.2)
    inputs = replace(make_inputs(1.3, 11.3), pose_stamp=SensorStamp(1.19, 11.3))
    assert_stopped(
        adapter.tick(inputs, sim_time=1.3, monotonic_time=11.3), DecisionReason.INVALID_STAMP
    )


def test_clock_pause_missed_tick_and_rewind_fail_closed(cfg):
    policy = Mock()
    policy.predict.return_value = [1.0, 0.0]
    adapter = OfflinePolicyAdapter(policy, cfg)
    assert_stopped(adapter.tick(None, sim_time=None, monotonic_time=1.0), DecisionReason.INVALID_CLOCK)
    tick(adapter, 1.0)
    assert tick(adapter, 1.2).velocity.linear > 0.0
    assert_stopped(tick(adapter, 1.2, 11.4), DecisionReason.CLOCK_STALLED)
    assert_stopped(tick(adapter, 1.4, 11.71), DecisionReason.MISSED_TICK)
    resumed = tick(adapter, 1.6, 11.91)
    assert resumed.velocity.linear == pytest.approx(0.024)
    assert_stopped(tick(adapter, 0.1, 12.0), DecisionReason.CLOCK_REWOUND)
    assert_stopped(tick(adapter, 1.8, 12.2), DecisionReason.CLOCK_REWOUND)
    assert policy.predict.call_count == 2


def test_wall_clock_cannot_grant_extra_acceleration_on_fast_sim(cfg):
    policy = Mock()
    policy.predict.return_value = [5.0, 9.0]
    adapter = OfflinePolicyAdapter(policy, cfg)
    tick(adapter, 1.0, 8.0)
    decision = tick(adapter, 1.2, 8.05)
    assert decision.policy_velocity == Velocity(0.35, 1.5)
    assert decision.velocity.linear == pytest.approx(0.006)
    assert decision.velocity.angular == pytest.approx(0.03)


def test_clearance_guard_uses_beams_between_policy_rays(cfg):
    policy = Mock()
    policy.predict.return_value = [1.0, 0.0]
    adapter = OfflinePolicyAdapter(policy, cfg)
    tick(adapter, 1.0)
    assert tick(adapter, 1.2).velocity.linear > 0.0

    inputs = make_inputs(1.4, 11.4)
    ranges = list(inputs.scan.ranges)
    ranges[22] = 0.2
    inputs = replace(inputs, scan=replace(inputs.scan, ranges=ranges))
    assert_stopped(
        adapter.tick(inputs, sim_time=1.4, monotonic_time=11.4), DecisionReason.CLEARANCE_GUARD
    )
    assert policy.predict.call_count == 1

    inputs = make_inputs(1.6, 11.6)
    assert_stopped(
        adapter.tick(
            replace(inputs, goal=PlanarGoal("map", 4.0, 0.0)), sim_time=1.6, monotonic_time=11.6
        ),
        DecisionReason.INVALID_OBSERVATION,
    )
    assert policy.predict.call_count == 1
