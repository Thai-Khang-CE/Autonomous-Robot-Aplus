import pytest
from robot_aplus_rl.navigation_episode import benchmark_command_cutoff_sim_ns


def arm():
    return dict(event="armed", state="armed", clock="CLOCK_MONOTONIC",
                boot_id="boot", epoch=3, pid=71, sim_ns=7_948_000_000,
                monotonic_ns=10_000_000_000)


def cutoff(event=None, **changes):
    return benchmark_command_cutoff_sim_ns(
        arm() if event is None else event, expected_boot_id="boot",
        expected_epoch=3, expected_process_id=71, **changes)


def test_cutoff_uses_native_integer_arm_and_keeps_hard_timeout():
    value = cutoff()
    assert value == 126_948_000_000
    assert arm()["sim_ns"] + 120_000_000_000 - value == 1_000_000_000


@pytest.mark.parametrize("changes", [
    dict(timeout_sim_ns=True), dict(goal_hold_sim_ns=False),
    dict(goal_hold_sim_ns=0), dict(goal_hold_sim_ns=120_000_000_000),
    dict(timeout_sim_ns=0),
])
def test_cutoff_rejects_invalid_or_missing_goal_hold_margin(changes):
    with pytest.raises(ValueError):
        cutoff(**changes)


def test_cutoff_rejects_old_epoch_and_old_process_origin():
    for field, value in [("epoch", 2), ("pid", 72), ("boot_id", "old")]:
        event = arm()
        event[field] = value
        with pytest.raises(ValueError):
            cutoff(event)

from robot_aplus_rl.terminal_command_window import verify_terminal_drain


def drain_evidence():
    metadata = dict(supervisor_pid=71, watchdog_pid=491, boot_id="boot",
                    native_arm_sim_ns=1_000_000_000, goal_hold_margin_sim_ns=1_000_000_000,
                    watchdog_epoch=3, supervisor_clock_epoch=3, command_cutoff_sim_ns=120_000_000_000,
                    native_timeout_sim_ns=121_000_000_000)
    events = [
        dict(event="scheduled_simulation_stop_accepted", pid=71, boot_id="boot", epoch=3,
             simulation_deadline_ns=120_000_000_000, monotonic_ns=10_050_000_000),
        dict(event="cmd_vel_publish_call", pid=71, boot_id="boot",
             monotonic_ns=10_200_000_000, linear_x=.02, angular_z=0.),
        dict(event="scheduled_simulation_stop_latched", pid=71, boot_id="boot", epoch=3,
             simulation_deadline_ns=120_000_000_000, simulation_time_ns=120_000_000_000,
             monotonic_ns=129_010_000_000, clock_valid=True),
    ]
    events.append(dict(event="terminal_cutoff_confirmed", pid=71, boot_id="boot", epoch=3,
                       simulation_deadline_ns=120_000_000_000, monotonic_ns=10_060_000_000))
    clocks = []
    for i in range(2401):
        wall_ns = 10_000_000_000 + i*50_000_000
        sim_ns = 1_000_000_000 + i*50_000_000
        clocks.append((wall_ns/1e9, sim_ns/1e9))
        events.append(dict(event="timer_end", monotonic_ns=wall_ns, sim_time=sim_ns/1e9))
    watchdog = [dict(event="episode_timeout", clock="CLOCK_MONOTONIC", boot_id="boot",
        pid=491, epoch=3, state="episode_timeout", sim_ns=121_000_000_000, monotonic_ns=130_000_000_000)]
    watchdog.append(dict(event="armed", clock="CLOCK_MONOTONIC", boot_id="boot",
        pid=491, epoch=3, state="armed", sim_ns=1_000_000_000, monotonic_ns=10_000_000_000))
    for stamp in range(129_020_000_000, 130_000_000_000, 50_000_000):
        watchdog.append(dict(event="lease_refresh", pid=491, state="active",
                             epoch=3, monotonic_ns=stamp))
    watchdog.sort(key=lambda r:r["monotonic_ns"])
    for record in events + watchdog:
        record.setdefault("clock", "CLOCK_MONOTONIC")
        record.setdefault("boot_id", "boot")
        record.setdefault("pid", 71 if record in events else 491)
    for record in events:
        record["emitter_pid"] = 71
        record["emitter_boot_id"] = "boot"
    ground = [dict(source_wall_s=w, sim_time_s=w-9., state=state, wheel_targets_zero=zero)
        for w,state,zero in [(10., "leased", False), (129.05, "leased", True),
                             (129.6, "leased", True), (130., "episode_timeout", True)]]
    return metadata, events, watchdog, ground, clocks


def test_terminal_proof_requires_real_zero_before_unchanged_native_timeout():
    metadata, events, watchdog, ground, clocks = drain_evidence()
    proof = verify_terminal_drain(metadata, events, watchdog, ground, clocks)
    assert proof["result"] == "PASS"
    assert proof["latched_monotonic_ns"] < proof["first_downstream_zero_monotonic_ns"]
    assert proof["first_downstream_zero_monotonic_ns"] < proof["native_timeout_monotonic_ns"]


@pytest.mark.parametrize("fault", ["late_publish", "native_schedule", "missing_ack",
                                  "wrong_epoch", "missing_zero", "clock_gap",
                                  "lease_after_timeout", "missing_native_timeout",
                                  "no_confirmation", "publish_before_confirmation",
                                  "wrong_confirmation_epoch"])
def test_terminal_proof_rejects_failed_or_unobserved_safety_transitions(fault):
    metadata, events, watchdog, ground, clocks = drain_evidence()
    if fault == "late_publish":
        events.append(dict(event="cmd_vel_publish_call", pid=71, boot_id="boot",
                           monotonic_ns=130_000_617_215, linear_x=.007, angular_z=0.))
    elif fault == "native_schedule":
        watchdog.append(dict(event="scheduled_stop_accepted"))
    elif fault == "no_confirmation":
        events = [r for r in events if r["event"] != "terminal_cutoff_confirmed"]
    elif fault == "publish_before_confirmation":
        events.append(dict(event="cmd_vel_publish_call", pid=71, boot_id="boot",
                           monotonic_ns=10_055_000_000, linear_x=.02, angular_z=0.))
    elif fault == "wrong_confirmation_epoch":
        next(r for r in events if r["event"] == "terminal_cutoff_confirmed")["epoch"] = 4
    elif fault == "missing_ack":
        events = [r for r in events if r["event"] != "scheduled_simulation_stop_accepted"]
    elif fault == "wrong_epoch":
        events[2]["epoch"] = 4
    elif fault == "missing_zero":
        ground = [ground[0], ground[-1]]
    elif fault == "clock_gap":
        events = [r for r in events if r["event"] != "timer_end"]
        events += [dict(event="timer_end", monotonic_ns=11_000_000_000, sim_time=2.),
                   dict(event="timer_end", monotonic_ns=13_000_000_000, sim_time=4.)]
    elif fault == "lease_after_timeout":
        watchdog.append(dict(event="lease_refresh", monotonic_ns=130_000_000_001))
    else:
        watchdog = []
    for record in events:
        record.setdefault("clock", "CLOCK_MONOTONIC"); record.setdefault("boot_id", "boot")
        record.setdefault("pid", 71); record.setdefault("monotonic_ns", 129_500_000_000)
        record.setdefault("emitter_pid", 71); record.setdefault("emitter_boot_id", "boot")
    for record in watchdog:
        record.setdefault("clock", "CLOCK_MONOTONIC"); record.setdefault("boot_id", "boot")
        record.setdefault("pid", 491); record.setdefault("monotonic_ns", 129_500_000_000)
    with pytest.raises(ValueError):
        verify_terminal_drain(metadata, events, watchdog, ground, clocks)


@pytest.mark.parametrize("options", [
    {},
    dict(benchmark_navigation=True, navigation_episode=True, navigation_method="nav2",
         benchmark_plan_path="not-a-plan"),
])
def test_zero_terminal_qualification_cannot_be_an_uncontrolled_or_heldout_run(tmp_path, options):
    pytest.importorskip("rclpy")
    from pathlib import Path
    import sys
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
    from verify_navigation_safety import run
    class Untouched:
        def resolve(self):
            raise AssertionError("invalid verification mode touched output")
    with pytest.raises(ValueError):
        run(tmp_path/"missing.yaml", "fixture", Untouched(),
            terminal_drain_zero_only=True, **options)


@pytest.mark.parametrize("fault", [
    "hard_timeout", "cutoff_early", "cutoff_late", "hold_margin",
    "native_origin", "negative_arm", "supervisor_clock", "watchdog_clock",
    "old_boot", "owner_pid", "watchdog_pid", "ros_clock_rewind",
])
def test_terminal_proof_rejects_forged_contract_and_clock_origin(fault):
    metadata, events, watchdog, ground, clocks = drain_evidence()
    if fault == "hard_timeout":
        metadata["native_timeout_sim_ns"] += 1
    elif fault == "cutoff_early":
        metadata["command_cutoff_sim_ns"] -= 1
    elif fault == "cutoff_late":
        metadata["command_cutoff_sim_ns"] += 1
    elif fault == "hold_margin":
        metadata["goal_hold_margin_sim_ns"] = 2_000_000_000
    elif fault == "native_origin":
        next(r for r in watchdog if r["event"] == "armed")["sim_ns"] += 1
    elif fault == "negative_arm":
        metadata["native_arm_sim_ns"] = -1
    elif fault == "supervisor_clock":
        events[0]["clock"] = "CLOCK_MONOTONIC_RAW"
    elif fault == "watchdog_clock":
        watchdog[0]["clock"] = "CLOCK_REALTIME"
    elif fault == "old_boot":
        watchdog[0]["boot_id"] = "previous_boot"
    elif fault == "owner_pid":
        events[0]["pid"] = 72
    elif fault == "watchdog_pid":
        watchdog[0]["pid"] = 492
    else:
        wall, sim = clocks[100]
        clocks[100] = (wall, clocks[99][1] - .001)
    with pytest.raises(ValueError):
        verify_terminal_drain(metadata, events, watchdog, ground, clocks)


def test_terminal_proof_distinguishes_trace_emitter_from_downstream_payload():
    metadata, events, watchdog, ground, clocks = drain_evidence()
    events.append(dict(event="downstream_status", pid=491, boot_id="boot",
                       emitter_pid=71, emitter_boot_id="boot", clock="CLOCK_MONOTONIC",
                       monotonic_ns=11_000_000_000))
    assert verify_terminal_drain(metadata, events, watchdog, ground, clocks)["result"] == "PASS"
    events[-1]["emitter_pid"] = 72
    with pytest.raises(ValueError, match="process identity"):
        verify_terminal_drain(metadata, events, watchdog, ground, clocks)


@pytest.mark.parametrize("fault", ["arm_after_accept", "missing_refresh", "late_refresh",
                                   "out_of_order_refresh", "out_of_order_status"])
def test_terminal_proof_requires_causal_arm_and_continuous_zero_lease(fault):
    metadata, events, watchdog, ground, clocks = drain_evidence()
    if fault == "arm_after_accept":
        next(r for r in watchdog if r["event"] == "armed")["monotonic_ns"] = 10_051_000_000
    elif fault == "missing_refresh":
        watchdog = [r for r in watchdog if r["event"] != "lease_refresh"]
    elif fault == "late_refresh":
        watchdog = [r for r in watchdog if r["event"] != "lease_refresh"
                    or r["monotonic_ns"] >= 129_500_000_000]
    elif fault == "out_of_order_refresh":
        watchdog[1],watchdog[2] = watchdog[2],watchdog[1]
    else:
        ground[1],ground[2] = ground[2],ground[1]
    with pytest.raises(ValueError):
        verify_terminal_drain(metadata, events, watchdog, ground, clocks)


@pytest.mark.parametrize("status_sim_s,state,zero,passes", [
    (121., "episode_timeout", True, True),
    (120.999999999, "episode_timeout", True, False),
    (121.001, "episode_timeout", True, False),
    (121., "expired", True, False),
    (121., "episode_timeout", False, False),
])
def test_terminal_status_uses_native_update_batch_not_trace_call_order(status_sim_s,state,zero,passes):
    metadata, events, watchdog, ground, clocks = drain_evidence()
    # Exact observed counterexample: status samples PreUpdate now8.768us
    # before Trace() samples its own clock, but both have the same sim_ns.
    ground.insert(-1,dict(source_wall_s=129.999991232,sim_time_s=status_sim_s,
                          state=state,wheel_targets_zero=zero))
    if passes:
        assert verify_terminal_drain(metadata,events,watchdog,ground,clocks)["result"] == "PASS"
    else:
        with pytest.raises(ValueError):
            verify_terminal_drain(metadata,events,watchdog,ground,clocks)


def test_streaming_terminal_reader_validates_discarded_rows(tmp_path):
    import json

    from robot_aplus_rl.terminal_command_window import read_terminal_supervisor_events

    path = tmp_path / "supervisor.jsonl"
    owner = dict(clock="CLOCK_MONOTONIC", monotonic_ns=10, emitter_boot_id="boot",
                 pid=71, emitter_pid=71)
    ignored = dict(owner, event="downstream_status", pid=491)
    zero = dict(owner, event="cmd_vel_publish_call", linear_x=0.0, angular_z=0.0)
    nonzero = dict(zero, angular_z=0.1)
    timer = dict(owner, event="timer_end", sim_time=10.0)
    metadata = dict(boot_id="boot", supervisor_pid=71)
    rows = [ignored, zero, nonzero, timer]
    path.write_text("".join(json.dumps(row) + "\n" for row in rows) + '{"event":')
    assert read_terminal_supervisor_events(path, metadata) == [nonzero, timer]

    path.write_text(json.dumps(dict(ignored, emitter_pid=72)) + "\n")
    with pytest.raises(ValueError, match="process identity"):
        read_terminal_supervisor_events(path, metadata)
