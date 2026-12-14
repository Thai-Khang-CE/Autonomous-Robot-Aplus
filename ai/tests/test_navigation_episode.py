import pytest
from robot_aplus_rl.navigation_episode import (
    PointGoalEpisodeMonitor, count_nonzero_candidate_rows, benchmark_arm_sim_time_s_from_event,
    benchmark_timeout_wall_s_from_event, unexpected_robot_contact,
    watchdog_episode_timeout_is_valid,
)
from robot_aplus_rl.navigation_readiness import WatchdogStatus

def make_monitor(**kwargs):
    values = dict(start_sim_s=10.0, start_x_m=0.0, start_y_m=0.0,
                  goal_x_m=1.0, goal_y_m=0.0, coordinate_frame="world")
    values.update(kwargs)
    return PointGoalEpisodeMonitor(**values)

def observe(monitor, sim, x=1.0, y=0.0, v=0.0, w=0.0, collision=False):
    return monitor.observe(sim_time_s=sim, x_m=x, y_m=y, linear_mps=v, angular_radps=w,
                           frame_id="world", collision=collision)

def test_goal_success_requires_continuous_stationary_hold():
    monitor = make_monitor()
    outcome = None
    for index in range(11):
        outcome = observe(monitor, 10.0 + index * 0.1).outcome
    assert outcome == "success"

def test_goal_hold_resets_when_robot_moves_or_leaves_tolerance():
    monitor = make_monitor()
    observe(monitor, 10.0); observe(monitor, 10.5)
    assert observe(monitor, 10.6, v=0.01).stopped_hold_sim_s == 0.0
    assert observe(monitor, 10.7).outcome is None
    assert observe(monitor, 10.8, x=0.7).stopped_hold_sim_s == 0.0

def test_goal_hold_does_not_bridge_stale_simulation_sample_gap():
    monitor = make_monitor(); observe(monitor, 10.0)
    update = observe(monitor, 10.5)
    assert update.stopped_hold_sim_s == 0.0 and update.outcome is None

def test_collision_precedes_goal_success():
    assert observe(make_monitor(), 10.2, collision=True).outcome == "collision"

def test_timeout_is_measured_in_simulation_time():
    monitor = make_monitor(timeout_sim_s=2.0)
    assert observe(monitor, 11.9, x=0.0).outcome is None
    assert observe(monitor, 12.0, x=0.0).outcome == "timeout"

def test_path_length_uses_ground_truth_displacements():
    monitor = make_monitor(); observe(monitor, 10.1, x=0.3)
    assert observe(monitor, 10.2, x=0.6).path_length_m == pytest.approx(0.6)

def test_point_goal_monitor_rejects_samples_from_a_different_frame():
    monitor = make_monitor()
    with pytest.raises(ValueError, match="does not match coordinate frame"):
        monitor.observe(
            sim_time_s=10.1, x_m=1.0, y_m=0.0, linear_mps=0.0,
            angular_radps=0.0, frame_id="base_footprint",
        )

def test_simulation_rewind_is_rejected():
    monitor = make_monitor(); observe(monitor, 10.2)
    with pytest.raises(ValueError, match="rewound"):
        observe(monitor, 10.1)

@pytest.mark.parametrize("pair,expected", [
    (("robot_aplus::base_link::collision", "desk::body::collision"), True),
    (("robot_aplus::left_wheel::collision", "floor::floor_link::collision"), False),
    (("/ground_plane/link/collision", "/robot_aplus/wheel/collision"), False),
    (("robot_aplus::base_link::collision", "playground_wall::body::collision"), True),
    (("robot_aplus::base_link::collision", "rack::body::floor_collision"), True),
    (("/robot_aplus/base_link/collision", "/floor_barrier/body/collision"), True),
    (("/world/lab/model/robot_aplus/link/base/collision/body", "desk::body::collision"), True),
    (("model/robot_aplus/link/wheel/collision/wheel", "/world/lab/model/floor/link/base/collision/floor"), False),
    (("/world/lab/model/robot_aplus_spare/link/base/collision/body", "desk::body::collision"), False),
    (("/world/lab/model/wall/link/robot_aplus/collision/face", "desk::body::collision"), False),
    (("/world/lab/model/robot_aplus/link/base/collision/body", "robot_aplus::wheel::collision"), False),
    (("desk::body::collision", "wall::body::collision"), False),
    (("robot_aplus::base_link::collision", "robot_aplus::wheel::collision"), False),
])
def test_unexpected_contact_filter(pair, expected):
    assert unexpected_robot_contact(*pair) is expected
def test_terminal_stop_verification_accepts_goal_hold_already_stopped():
    from verify_policy_navigation import verify_stopping
    truth = []
    odometry = []
    for index in range(56):
        stamp = 9.8 + index * 0.01
        state = "emergency_stop" if stamp >= 10.0 else "leased"
        truth.append((stamp, stamp, 1.0, 2.0, state, True, 0.0))
        odometry.append((stamp, stamp, 0.0, 0.0, 0.0, 0.0, 0.0))
    result = verify_stopping(truth, odometry, 10.0, require_pre_fault_motion=False)
    assert result["stop_gazebo_wall_s"] < 0.85
    assert result["stop_odom_wall_s"] < 0.85

def test_benchmark_episode_uses_the_authoritative_watchdog_arm_event():
    event = {
        "event": "armed", "state": "armed", "clock": "CLOCK_MONOTONIC",
        "boot_id": "boot-a", "epoch": 4, "pid": 71,
        "sim_ns": 6_728_000_000, "monotonic_ns": 123_000_000_000,
    }
    assert benchmark_arm_sim_time_s_from_event(
        event, expected_boot_id="boot-a", expected_epoch=4, expected_process_id=71,
    ) == pytest.approx(6.728)


@pytest.mark.parametrize("field,value", [
    ("boot_id", "other-boot"), ("epoch", 3), ("pid", 72),
    ("clock", "CLOCK_REALTIME"), ("event", "reset"),
])
def test_benchmark_arm_event_rejects_wrong_identity_or_clock(field, value):
    event = {
        "event": "armed", "state": "armed", "clock": "CLOCK_MONOTONIC",
        "boot_id": "boot-a", "epoch": 4, "pid": 71,
        "sim_ns": 6_728_000_000, "monotonic_ns": 123_000_000_000,
    }
    event[field] = value
    with pytest.raises(ValueError):
        benchmark_arm_sim_time_s_from_event(
            event, expected_boot_id="boot-a", expected_epoch=4, expected_process_id=71,
        )


def test_fresh_zero_target_episode_timeout_after_120_sim_seconds_is_valid():
    status = WatchdogStatus(
        state="episode_timeout", source_wall_s=20.0, simulation_time_s=126.728,
        boot_id="boot-a", epoch=4, process_id=71, wheel_targets_zero=True,
    )
    assert watchdog_episode_timeout_is_valid(
        status, now_wall_s=20.1, expected_boot_id="boot-a", expected_epoch=4,
        expected_process_id=71, episode_start_sim_s=6.728, timeout_sim_s=120.0,
    )


@pytest.mark.parametrize("changes", [
    {"wheel_targets_zero": False},
    {"state": "expired"},
    {"boot_id": "old-boot"},
    {"epoch": 3},
    {"process_id": 72},
    {"simulation_time_s": 126.727},
    {"source_wall_s": 19.6},
])
def test_episode_timeout_rejects_unsafe_stale_or_early_status(changes):
    values = dict(
        state="episode_timeout", source_wall_s=20.0, simulation_time_s=126.728,
        boot_id="boot-a", epoch=4, process_id=71, wheel_targets_zero=True,
    )
    values.update(changes)
    status = WatchdogStatus(**values)
    assert not watchdog_episode_timeout_is_valid(
        status, now_wall_s=20.1, expected_boot_id="boot-a", expected_epoch=4,
        expected_process_id=71, episode_start_sim_s=6.728, timeout_sim_s=120.0,
    )


def test_benchmark_timeout_event_exposes_the_actual_monotonic_trigger():
    event = {
        "event": "episode_timeout", "state": "episode_timeout",
        "clock": "CLOCK_MONOTONIC", "boot_id": "boot-a",
        "epoch": 4, "pid": 71, "sim_ns": 126_728_000_000,
        "monotonic_ns": 120_646_487_803_955,
    }
    assert benchmark_timeout_wall_s_from_event(
        event, expected_boot_id="boot-a", expected_epoch=4, expected_process_id=71,
        episode_start_sim_s=6.728, timeout_sim_s=120.0,
    ) == pytest.approx(120_646.487803955)


@pytest.mark.parametrize("field,value", [
    ("boot_id", "other-boot"), ("epoch", 3), ("pid", 72),
    ("clock", "CLOCK_REALTIME"), ("event", "estop_request"),
    ("state", "emergency_stop"), ("sim_ns", 126_727_999_999),
])
def test_benchmark_timeout_event_rejects_wrong_identity_or_early_time(field, value):
    event = {
        "event": "episode_timeout", "state": "episode_timeout",
        "clock": "CLOCK_MONOTONIC", "boot_id": "boot-a",
        "epoch": 4, "pid": 71, "sim_ns": 126_728_000_000,
        "monotonic_ns": 120_646_487_803_955,
    }
    event[field] = value
    with pytest.raises(ValueError):
        benchmark_timeout_wall_s_from_event(
            event, expected_boot_id="boot-a", expected_epoch=4, expected_process_id=71,
            episode_start_sim_s=6.728, timeout_sim_s=120.0,
        )

def test_terminal_stop_dwell_uses_simulation_time_and_wall_time_for_deadline():
    from verify_policy_navigation import verify_stopping

    # Gazebo advances 0.05 simulation seconds per 0.15 wall seconds. The stopped
    # dwell is therefore reached later in wall time, while stop latency remains
    # measured from the monotonic wall timestamp of the first stable sample.
    truth = [
        (4.00, 99.85, 0.0, 0.0, "leased", False, 0.0),
        (4.02, 99.90, 0.0, 0.0, "leased", False, 0.0),
        (4.04, 99.95, 0.0005, 0.0, "leased", False, 0.0),
    ]
    odometry = [
        (4.00, 99.85, 0.0, 0.0, 0.01, 0.0, 0.0),
        (4.02, 99.90, 0.0, 0.0, 0.01, 0.0, 0.0),
        (4.04, 99.95, 0.0005, 0.0, 0.01, 0.0, 0.0),
    ]
    for index in range(5):
        sim = 4.05 + index * 0.05
        wall = 100.05 + index * 0.15
        truth.append((sim, wall, 0.0005, 0.0, "emergency_stop", True, 0.0))
        odometry.append((sim, wall, 0.0005, 0.0, 0.0, 0.0, 0.0))

    result = verify_stopping(truth, odometry, 100.0)
    assert result["stop_gazebo_wall_s"] == pytest.approx(0.05)
    assert result["stop_odom_wall_s"] == pytest.approx(0.05)
    assert result["confirmed_stopped_ground_sim"] == pytest.approx(4.05)
    assert result["confirmed_stopped_odom_sim"] == pytest.approx(4.05)



def test_candidate_counter_uses_velocity_columns_not_monotonic_timestamp():
    rows = [
        (10.0, 10.001, 0.0, 0.0, 10_001_000_000),
        (10.1, 10.101, 0.02, 0.0, 10_101_000_000),
        (10.2, 10.201, 0.0, -0.04, 10_201_000_000),
    ]
    assert count_nonzero_candidate_rows(rows) == 2
    assert count_nonzero_candidate_rows(rows[:1]) == 0


def test_candidate_counter_rejects_nonfinite_velocity():
    with pytest.raises(ValueError, match="finite"):
        count_nonzero_candidate_rows([(1.0, 1.0, float("nan"), 0.0, 1_000_000_000)])


@pytest.mark.parametrize("offset_ns, expected", [(-1, False), (0, True), (1, True)])
def test_timeout_exact_native_deadline_uses_integer_nanoseconds(offset_ns, expected):
    # Raw Gazebo failure: 7.948 + 120.0 becomes 127.94800000000001.
    status = WatchdogStatus(
        state="episode_timeout", source_wall_s=20.0,
        simulation_time_s=(127_948_000_000 + offset_ns) / 1e9,
        boot_id="boot-a", epoch=4, process_id=71, wheel_targets_zero=True,
    )
    assert watchdog_episode_timeout_is_valid(
        status, now_wall_s=20.1, expected_boot_id="boot-a", expected_epoch=4,
        expected_process_id=71, episode_start_sim_s=7.948, timeout_sim_s=120.0,
    ) is expected


@pytest.mark.parametrize("field,value", [
    ("simulation_time_s", float("nan")),
    ("simulation_time_s", float("inf")),
    ("source_wall_s", float("nan")),
])
def test_timeout_rejects_nonfinite_status_timestamps(field, value):
    values = dict(state="episode_timeout", source_wall_s=20.0,
        simulation_time_s=127.948, boot_id="boot-a", epoch=4,
        process_id=71, wheel_targets_zero=True)
    values[field] = value
    assert not watchdog_episode_timeout_is_valid(
        WatchdogStatus(**values), now_wall_s=20.1,
        expected_boot_id="boot-a", expected_epoch=4,
        expected_process_id=71, episode_start_sim_s=7.948, timeout_sim_s=120.0,
    )


@pytest.mark.parametrize("offset_ns, expected", [(-1, None), (0, "timeout"), (1, "timeout")])
def test_monitor_and_watchdog_agree_on_fractional_native_deadline(offset_ns, expected):
    monitor = make_monitor(start_sim_s=8.003)
    terminal_ns = 128_003_000_000 + offset_ns
    update = observe(monitor, terminal_ns / 1e9, x=0.0)
    assert update.outcome == expected
    if expected == "timeout":
        assert update.elapsed_sim_s >= 120.0


def test_goal_hold_requires_full_billion_nanoseconds_without_float_epsilon():
    monitor = make_monitor(start_sim_s=0.001)
    for offset_ns in range(0, 1_000_000_000, 100_000_000):
        assert observe(monitor, (1_000_000 + offset_ns) / 1e9).outcome is None
    assert observe(monitor, 1_000_999_999 / 1e9).outcome is None
    assert observe(monitor, 1_001_000_000 / 1e9).outcome == "success"


def test_live_timeout_validation_samples_clock_after_a_new_status(monkeypatch):
    # Actual zero-only run: publish spans 139156.679958--139156.706401;
    # the observer receives a valid timeout sourced at 139156.695300 meanwhile.
    status = WatchdogStatus(
        state="episode_timeout", source_wall_s=139156.695300,
        simulation_time_s=133.658, boot_id="boot-a", epoch=0,
        process_id=541, wheel_targets_zero=True,
    )
    arguments = dict(expected_boot_id="boot-a", expected_epoch=0,
        expected_process_id=541, episode_start_sim_s=13.634, timeout_sim_s=120.0)
    assert not watchdog_episode_timeout_is_valid(
        status, now_wall_s=139156.679865801, **arguments,
    )
    monkeypatch.setattr("robot_aplus_rl.navigation_episode.time.monotonic",
        lambda: 139156.706448855)
    assert watchdog_episode_timeout_is_valid(status, **arguments)


@pytest.mark.parametrize("field,value", [
    ("source_wall_s", 139156.0),
    ("source_wall_s", 139157.0),
    ("source_wall_s", float("nan")),
    ("epoch", 1),
    ("boot_id", "other-boot"),
    ("process_id", 542),
    ("wheel_targets_zero", False),
    ("simulation_time_s", 133.633999999),
])
def test_live_timeout_validation_preserves_safety_rejections(monkeypatch, field, value):
    values = dict(state="episode_timeout", source_wall_s=139156.695300,
        simulation_time_s=133.658, boot_id="boot-a", epoch=0,
        process_id=541, wheel_targets_zero=True)
    values[field] = value
    monkeypatch.setattr("robot_aplus_rl.navigation_episode.time.monotonic",
        lambda: 139156.706448855)
    assert not watchdog_episode_timeout_is_valid(
        WatchdogStatus(**values), expected_boot_id="boot-a", expected_epoch=0,
        expected_process_id=541, episode_start_sim_s=13.634, timeout_sim_s=120.0,
    )
