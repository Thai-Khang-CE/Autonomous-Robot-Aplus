from dataclasses import replace
import math
import multiprocessing
from time import monotonic, sleep

import numpy as np
import pytest

from robot_aplus_rl.command_supervisor import (
    CommandSafetySupervisor,
    PolicyCommand,
    SafetyFeedback,
    StopReason,
)
from robot_aplus_rl.offline_control import OfflineInputs, OfflinePolicyAdapter, SensorStamp, Velocity
from robot_aplus_rl.scan_observation import LaserScan, PlanarGoal, PlanarPose


def make_feedback(now, sim=2.0):
    stamp = SensorStamp(sim, now)
    inputs = OfflineInputs(
        LaserScan("lidar_link", (2.0,) * 360, -math.pi, math.tau / 359, 0.08, 10.0),
        stamp,
        PlanarPose("odom", 0.0, 0.0, 0.0),
        stamp,
        PlanarGoal("odom", 4.0, 0.0),
    )
    return SafetyFeedback(inputs, sim, now, True)


def assert_zero(decision, reason):
    assert decision.reason == reason
    assert decision.velocity == Velocity()


def moving_supervisor(cfg):
    supervisor = CommandSafetySupervisor(cfg)
    assert supervisor.arm(10.0)
    decision = supervisor.tick(
        10.05, PolicyCommand(Velocity(0.25, 0.7), 10.02), make_feedback(10.05),
        has_exclusive_route=True,
    )
    assert decision.velocity.linear == pytest.approx(0.006)
    assert decision.velocity.angular == pytest.approx(0.03)
    return supervisor


@pytest.mark.parametrize(
    "mutate, reason",
    [
        (lambda fb: replace(fb, has_tf=False), StopReason.MISSING_TF),
        (lambda fb: replace(fb, inputs=None), StopReason.MISSING_FEEDBACK),
        (lambda fb: replace(fb, clock_advanced_at=9.7), StopReason.CLOCK_FAULT),
        (lambda fb: replace(fb, has_clock_rewound=True), StopReason.CLOCK_FAULT),
        (lambda fb: replace(fb, inputs=replace(fb.inputs, scan_stamp=SensorStamp(1.99, 10.1))),
         StopReason.STALE_FEEDBACK),
        (lambda fb: replace(fb, inputs=replace(fb.inputs, scan_stamp=SensorStamp(1.0, 10.1))),
         StopReason.STALE_FEEDBACK),
        (lambda fb: replace(fb, inputs=replace(fb.inputs, pose_stamp=SensorStamp(2.0, 9.7))),
         StopReason.STALE_FEEDBACK),
        (lambda fb: replace(fb, inputs=replace(fb.inputs, goal=PlanarGoal("map", 4.0, 0.0))),
         StopReason.INVALID_OBSERVATION),
        (lambda fb: replace(fb, inputs=replace(
            fb.inputs, scan=replace(fb.inputs.scan, ranges=(math.nan,) * 360)
        )), StopReason.INVALID_OBSERVATION),
        (lambda fb: replace(fb, inputs=replace(
            fb.inputs, scan=replace(fb.inputs.scan, ranges=(0.2,) + (2.0,) * 359)
        )), StopReason.CLEARANCE_GUARD),
    ],
)
def test_supervisor_stops_on_independent_feedback_fault(cfg, mutate, reason):
    supervisor = moving_supervisor(cfg)
    decision = supervisor.tick(
        10.1, PolicyCommand(Velocity(0.25, 0.0), 10.07), mutate(make_feedback(10.1)),
        has_exclusive_route=True,
    )
    assert_zero(decision, reason)


def test_tighter_policy_approach_tolerance_does_not_change_episode_success_radius(cfg):
    supervisor = CommandSafetySupervisor(cfg, goal_approach_tolerance_m=0.15)
    assert supervisor.arm(10.0)
    feedback = make_feedback(10.05)
    feedback = replace(
        feedback,
        inputs=replace(feedback.inputs, goal=PlanarGoal("odom", 0.20, 0.0)),
    )
    decision = supervisor.tick(
        10.05, PolicyCommand(Velocity(0.07, 0.0), 10.04), feedback,
        has_exclusive_route=True,
    )
    assert decision.reason == StopReason.FORWARDED
    assert decision.velocity.linear > 0.0


@pytest.mark.parametrize("tolerance", [0.0, -0.1, 0.3, math.nan, True])
def test_supervisor_rejects_invalid_goal_approach_tolerance(cfg, tolerance):
    with pytest.raises(ValueError, match="goal approach tolerance"):
        CommandSafetySupervisor(cfg, goal_approach_tolerance_m=tolerance)


@pytest.mark.parametrize(
    "candidate, reason",
    [
        (None, StopReason.MISSING_COMMAND),
        (PolicyCommand(Velocity(0.25, 0.0), 9.7), StopReason.STALE_COMMAND),
        (PolicyCommand(Velocity(0.25, 0.0), 10.11), StopReason.STALE_COMMAND),
        (PolicyCommand(Velocity(0.25, 0.0), 10.01), StopReason.STALE_COMMAND),
        (PolicyCommand(Velocity(float("nan"), 0), 10.09), StopReason.INVALID_COMMAND),
        (PolicyCommand(Velocity(0, float("inf")), 10.09), StopReason.INVALID_COMMAND),
        (PolicyCommand(Velocity(0.251, 0), 10.09), StopReason.INVALID_COMMAND),
        (PolicyCommand(Velocity(-0.1, 0), 10.09), StopReason.INVALID_COMMAND),
        (PolicyCommand(Velocity(), 10.09), StopReason.FORWARDED),
    ],
)
def test_invalid_or_explicit_stop_candidate_produces_zero(cfg, candidate, reason):
    supervisor = moving_supervisor(cfg)
    decision = supervisor.tick(10.1, candidate, make_feedback(10.1), has_exclusive_route=True)
    assert_zero(decision, reason)


def test_old_command_cannot_resume_after_feedback_recovers(cfg):
    supervisor = moving_supervisor(cfg)
    old = PolicyCommand(Velocity(0.2, 0.0), 10.06)
    assert_zero(
        supervisor.tick(
            10.1, old, replace(make_feedback(10.1), has_tf=False), has_exclusive_route=True
        ),
        StopReason.MISSING_TF,
    )
    assert_zero(
        supervisor.tick(10.15, old, make_feedback(10.15), has_exclusive_route=True),
        StopReason.STALE_COMMAND,
    )
    new = PolicyCommand(old.velocity, 10.16)
    assert supervisor.tick(
        10.2, new, make_feedback(10.2), has_exclusive_route=True
    ).velocity.linear == pytest.approx(0.006)


def test_startup_routing_conflict_and_timer_overrun_disarm(cfg):
    supervisor = CommandSafetySupervisor(cfg)
    candidate = PolicyCommand(Velocity(0.2, 0.0), 9.99)
    assert_zero(supervisor.tick(10.0, candidate, make_feedback(10.0), has_exclusive_route=True),
                StopReason.DISARMED)
    supervisor = moving_supervisor(cfg)
    assert_zero(supervisor.tick(10.1, candidate, make_feedback(10.1), has_exclusive_route=False),
                StopReason.ROUTING_CONFLICT)
    assert_zero(supervisor.tick(10.15, candidate, make_feedback(10.15), has_exclusive_route=True),
                StopReason.DISARMED)
    assert supervisor.arm(10.16)
    assert_zero(supervisor.tick(10.5, candidate, make_feedback(10.5), has_exclusive_route=True),
                StopReason.TIMER_OVERRUN)


def test_emergency_stop_is_immediate_latched_and_cannot_arm(cfg):
    supervisor = moving_supervisor(cfg)
    assert_zero(supervisor.emergency_stop(), StopReason.EMERGENCY_STOP)
    assert not supervisor.arm(10.1)
    assert_zero(
        supervisor.tick(
            10.15, PolicyCommand(Velocity(0.2, 0.0), 10.14), make_feedback(10.15),
            has_exclusive_route=True,
        ), StopReason.EMERGENCY_STOP,
    )


def _policy_process(cfg, pipe, ready, start_work, enter_hang, release):
    class HangOnSecondPrediction:
        calls = 0

        def predict(self, observation):
            self.calls += 1
            if self.calls == 2:
                enter_hang.set()
                if not release.wait(5):
                    raise TimeoutError("test did not release model")
            return np.array([1.0, 0.0], dtype=np.float32)

    adapter = OfflinePolicyAdapter(HangOnSecondPrediction(), cfg)
    ready.set()
    if not start_work.wait(5):
        raise TimeoutError("test did not start model")
    start = monotonic() - 0.1
    adapter.tick(make_feedback(start, 1.0).inputs, sim_time=1.0, monotonic_time=start)
    stamp = monotonic()
    result = adapter.tick(make_feedback(stamp, 1.1).inputs, sim_time=1.1, monotonic_time=stamp)
    pipe.send(PolicyCommand(result.velocity, stamp))
    stamp = monotonic()
    result = adapter.tick(make_feedback(stamp, 1.2).inputs, sim_time=1.2, monotonic_time=stamp)
    pipe.send(PolicyCommand(result.velocity, stamp))
    pipe.close()


def test_supervisor_expires_command_while_policy_process_is_blocked(cfg):
    ctx = multiprocessing.get_context("spawn")
    receive, send = ctx.Pipe(duplex=False)
    blocked, release = ctx.Event(), ctx.Event()
    ready, start_work = ctx.Event(), ctx.Event()
    worker = ctx.Process(target=_policy_process, args=(cfg, send, ready, start_work, blocked, release))
    supervisor = CommandSafetySupervisor(cfg)
    worker.start()
    send.close()
    try:
        assert ready.wait(8)
        assert supervisor.arm(monotonic())
        start_work.set()
        assert receive.poll(2)
        command = receive.recv()
        assert blocked.wait(2)
        now = monotonic()
        first = supervisor.tick(now, command, make_feedback(now), has_exclusive_route=True)
        assert first.velocity.linear > 0
        while monotonic() < command.created_at + 0.8:
            now = monotonic()
            result = supervisor.tick(now, command, make_feedback(now), has_exclusive_route=True)
            if result.reason == StopReason.STALE_COMMAND:
                assert_zero(result, StopReason.STALE_COMMAND)
                assert worker.is_alive()
                assert not release.is_set()
                print(f"blocked worker: supervisor zero at candidate age {now - command.created_at:.3f}s")
                break
            sleep(0.01)
        else:
            pytest.fail("supervisor did not expire the blocked worker's candidate")
        release.set()
        assert receive.poll(2)
        late = receive.recv()
        now = monotonic()
        assert_zero(
            supervisor.tick(now, late, make_feedback(now), has_exclusive_route=True),
            StopReason.STALE_COMMAND,
        )
    finally:
        start_work.set()
        release.set()
        receive.close()
        worker.join(3)
        if worker.is_alive():
            worker.terminate()
            worker.join(2)
    assert worker.exitcode == 0


def test_verified_no_returns_preserve_other_sensor_safety_checks(cfg):
    from robot_aplus_rl.scan_observation import ScanMount

    supervisor = CommandSafetySupervisor(cfg, mount=ScanMount(is_positive_infinity_no_return=True))
    assert supervisor.arm(10.0)
    feedback = make_feedback(10.05)
    scan = feedback.inputs.scan
    inputs = replace(feedback.inputs, scan=replace(scan, ranges=(math.inf,) * 360))
    feedback = replace(feedback, inputs=inputs)
    candidate = PolicyCommand(Velocity(0.02, 0.0), 10.03)
    assert supervisor.tick(10.05, candidate, feedback, has_exclusive_route=True).velocity.linear > 0
    for invalid, reason in (
        (math.nan, StopReason.INVALID_OBSERVATION),
        (-math.inf, StopReason.INVALID_OBSERVATION),
        (0.05, StopReason.INVALID_OBSERVATION),
        (0.12, StopReason.CLEARANCE_GUARD),
    ):
        modified = replace(inputs, scan=replace(scan, ranges=(invalid,) + (math.inf,) * 359))
        feedback = replace(feedback, inputs=modified)
        assert_zero(supervisor.tick(10.1, candidate, feedback, has_exclusive_route=True), reason)

    missing = replace(feedback, inputs=None)
    assert_zero(
        supervisor.tick(10.15, candidate, missing, has_exclusive_route=True), StopReason.MISSING_FEEDBACK
    )
    stale = replace(feedback, inputs=inputs, clock_advanced_at=10.37)
    assert_zero(
        supervisor.tick(10.37, candidate, stale, has_exclusive_route=True), StopReason.STALE_FEEDBACK
    )


def test_pause_invalidates_arm_and_requires_fresh_sensors_and_command(cfg):
    supervisor = CommandSafetySupervisor(cfg)
    assert supervisor.arm(10.0, make_feedback(10.0, 2.0))
    initial = PolicyCommand(Velocity(0.02, 0.0), 10.03)
    assert_zero(
        supervisor.tick(10.05, initial, make_feedback(10.0, 2.0),
                        has_exclusive_route=True),
        StopReason.STALE_FEEDBACK,
    )
    assert supervisor.tick(
        10.1, PolicyCommand(initial.velocity, 10.08), make_feedback(10.1, 2.1),
        has_exclusive_route=True,
    ).velocity.linear > 0
    # /clock stops advancing while monotonic wall time continues.
    paused = replace(make_feedback(10.1, 2.1), clock_advanced_at=10.1)
    assert_zero(
        supervisor.tick(10.42, initial, paused, has_exclusive_route=True),
        StopReason.TIMER_OVERRUN,
    )
    assert_zero(
        supervisor.tick(10.46, PolicyCommand(initial.velocity, 10.45),
                        make_feedback(10.46, 2.1), has_exclusive_route=True),
        StopReason.DISARMED,
    )
    assert not supervisor.arm(10.47, paused)
    resumed = make_feedback(10.5, 2.2)
    assert supervisor.arm(10.5, resumed)
    assert_zero(
        supervisor.tick(10.55, PolicyCommand(initial.velocity, 10.52),
                        resumed, has_exclusive_route=True),
        StopReason.STALE_FEEDBACK,
    )
    fresh = make_feedback(10.6, 2.3)
    assert_zero(
        supervisor.tick(10.6, initial, fresh, has_exclusive_route=True),
        StopReason.STALE_COMMAND,
    )
    assert supervisor.tick(
        10.65, PolicyCommand(initial.velocity, 10.62),
        make_feedback(10.65, 2.35), has_exclusive_route=True,
    ).velocity.linear > 0


def test_stalled_sim_clock_disarms_without_waiting_for_new_candidate(cfg):
    supervisor = CommandSafetySupervisor(cfg)
    assert supervisor.arm(10.0)
    candidate = PolicyCommand(Velocity(0.02, 0.0), 10.02)
    assert supervisor.tick(10.05, candidate, make_feedback(10.05), has_exclusive_route=True
                           ).velocity.linear > 0
    paused = replace(make_feedback(10.1), clock_advanced_at=10.05)
    assert supervisor.tick(10.1, candidate, paused, has_exclusive_route=True
                           ).velocity.linear > 0
    assert_zero(
        supervisor.tick(10.37, candidate, paused, has_exclusive_route=True),
        StopReason.CLOCK_FAULT,
    )
    assert_zero(
        supervisor.tick(10.45, PolicyCommand(candidate.velocity, 10.44),
                        make_feedback(10.45), has_exclusive_route=True),
        StopReason.DISARMED,
    )


def test_fresh_delayed_candidate_can_recover_after_command_wait(cfg):
    supervisor = CommandSafetySupervisor(cfg)
    assert supervisor.arm(10.0)
    for now in (10.05, 10.10):
        assert_zero(supervisor.tick(now, None, make_feedback(now),
                                    has_exclusive_route=True), StopReason.MISSING_COMMAND)
    # Inference began after arm; delivery took 130 ms, within the 300 ms TTL.
    candidate = PolicyCommand(Velocity(0.02, 0.04), 10.02)
    decision = supervisor.tick(10.15, candidate, make_feedback(10.15),
                               has_exclusive_route=True)
    assert decision.reason == StopReason.FORWARDED
    assert decision.velocity.linear > 0


def test_command_wait_does_not_advance_feedback_recovery_boundary(cfg):
    supervisor = moving_supervisor(cfg)
    old = PolicyCommand(Velocity(0.02, 0.04), 10.06)
    assert_zero(supervisor.tick(10.10, old, replace(make_feedback(10.10), has_tf=False),
                               has_exclusive_route=True), StopReason.MISSING_TF)
    for now in (10.15, 10.20):
        assert_zero(supervisor.tick(now, old, make_feedback(now),
                                   has_exclusive_route=True), StopReason.STALE_COMMAND)
    fresh = PolicyCommand(old.velocity, 10.12)
    decision = supervisor.tick(10.25, fresh, make_feedback(10.25),
                               has_exclusive_route=True)
    assert decision.reason == StopReason.FORWARDED
    assert decision.velocity.linear > 0


def test_missing_command_while_moving_invalidates_prior_motion_command(cfg):
    supervisor = moving_supervisor(cfg)
    assert_zero(supervisor.tick(10.10, None, make_feedback(10.10),
                               has_exclusive_route=True), StopReason.MISSING_COMMAND)
    old = PolicyCommand(Velocity(0.25, 0.7), 10.02)
    assert_zero(supervisor.tick(10.15, old, make_feedback(10.15),
                               has_exclusive_route=True), StopReason.STALE_COMMAND)
    fresh = PolicyCommand(Velocity(0.02, 0.04), 10.12)
    decision = supervisor.tick(10.20, fresh, make_feedback(10.20), has_exclusive_route=True)
    assert decision.reason == StopReason.FORWARDED


def test_recovery_candidate_order_and_ttl(cfg):
    supervisor = moving_supervisor(cfg)
    candidate = PolicyCommand(Velocity(0.02, 0.04), 10.06)
    assert supervisor.tick(10.10, candidate, make_feedback(10.10),
                           has_exclusive_route=True).reason == StopReason.FORWARDED
    # Holding the same command is permitted only while its original TTL holds.
    assert supervisor.tick(10.15, candidate, make_feedback(10.15),
                           has_exclusive_route=True).reason == StopReason.FORWARDED
    older = PolicyCommand(candidate.velocity, 10.05)
    assert_zero(supervisor.tick(10.20, older, make_feedback(10.20),
                               has_exclusive_route=True), StopReason.STALE_COMMAND)
    for now in (10.25, 10.30, 10.35, 10.40):
        assert_zero(supervisor.tick(now, candidate, make_feedback(now),
                                   has_exclusive_route=True), StopReason.STALE_COMMAND)
    fresh = PolicyCommand(candidate.velocity, 10.32)
    assert supervisor.tick(10.45, fresh, make_feedback(10.45),
                           has_exclusive_route=True).reason == StopReason.FORWARDED


def test_disarmed_never_accepts_fresh_nonzero_candidate(cfg):
    supervisor = CommandSafetySupervisor(cfg)
    for now in (10.0, 10.05, 10.10):
        assert_zero(supervisor.tick(now, PolicyCommand(Velocity(0.02,0.04),now),
                                   make_feedback(now), has_exclusive_route=True),
                    StopReason.DISARMED)
