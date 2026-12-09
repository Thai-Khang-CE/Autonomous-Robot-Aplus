from robot_aplus_rl.navigation_readiness import (
    can_wait_for_startup_scan_refresh,
    parse_lifecycle_state,
    parse_watchdog_status,
    nav2_goal_may_be_published,
    transform_stamp_is_valid,
    watchdog_status_is_ready,
)


BOOT = "12345678-1234-5678-1234-567812345678"


def test_lifecycle_cli_active_state_is_recognized_with_ansi_output():
    assert parse_lifecycle_state(0, "\x1b[34mactive [3]\x1b[0m\n") == "active"


def test_lifecycle_cli_inactive_and_failed_queries_are_not_active():
    assert parse_lifecycle_state(0, "inactive [2]\n") == "inactive [2]"
    assert parse_lifecycle_state(1, "active [3]\n", "service unavailable") != "active"


def test_lifecycle_cli_unknown_state_is_not_active():
    assert parse_lifecycle_state(0, "transitioning\n") == "query_exit_0: transitioning"


def test_robot_motion_transform_must_be_current_simulation_time():
    assert transform_stamp_is_valid(10.0, 10.0, max_future_s=0.300)
    assert transform_stamp_is_valid(9.701, 10.0, max_future_s=0.300)
    assert transform_stamp_is_valid(10.001, 10.0, max_future_s=0.300)
    assert not transform_stamp_is_valid(9.699, 10.0, max_future_s=0.300)
    assert not transform_stamp_is_valid(10.301, 10.0, max_future_s=0.300)


def test_amcl_postdated_map_transform_uses_only_configured_future_tolerance():
    assert transform_stamp_is_valid(11.0, 10.0, max_future_s=1.000001)
    assert not transform_stamp_is_valid(11.001, 10.0, max_future_s=1.000001)
    assert not transform_stamp_is_valid(9.699, 10.0, max_future_s=1.000001)


def test_transform_timestamp_rejects_nonfinite_and_invalid_limits():
    assert not transform_stamp_is_valid(float("nan"), 10.0)
    assert not transform_stamp_is_valid(10.0, float("inf"))
    assert not transform_stamp_is_valid(10.0, 10.0, max_age_s=-0.1)


def test_nav2_goal_requires_both_arms_and_fresh_post_arm_inputs():
    assert not nav2_goal_may_be_published(
        supervisor_armed=False, downstream_armed=True, fresh_post_arm_inputs=True,
    )
    assert not nav2_goal_may_be_published(
        supervisor_armed=True, downstream_armed=False, fresh_post_arm_inputs=True,
    )
    assert not nav2_goal_may_be_published(
        supervisor_armed=True, downstream_armed=True, fresh_post_arm_inputs=False,
    )
    assert nav2_goal_may_be_published(
        supervisor_armed=True, downstream_armed=True, fresh_post_arm_inputs=True,
    )


def _status(*, state="awaiting_command", wall="99.9", boot=BOOT, epoch="3",
            pid="42", zero="true"):
    return (
        f"{state} wheel_targets_zero={zero} sim=12.3 wall={wall} "
        f"boot={boot} epoch={epoch} pid={pid}"
    )


def test_fresh_zero_watchdog_status_from_current_epoch_is_ready():
    parsed = parse_watchdog_status(_status())
    assert watchdog_status_is_ready(
        parsed, now_wall_s=100.0, expected_boot_id=BOOT, expected_epoch=3,
        epoch_started_wall_s=99.0,
    )


def test_old_source_timestamp_is_rejected_even_when_just_received():
    parsed = parse_watchdog_status(_status(wall="99.699"))
    assert not watchdog_status_is_ready(
        parsed, now_wall_s=100.0, expected_boot_id=BOOT, expected_epoch=3,
        epoch_started_wall_s=99.0,
    )


def test_previous_epoch_status_is_rejected():
    parsed = parse_watchdog_status(_status(epoch="2"))
    assert not watchdog_status_is_ready(
        parsed, now_wall_s=100.0, expected_boot_id=BOOT, expected_epoch=3,
        epoch_started_wall_s=99.0,
    )


def test_different_boot_id_is_rejected():
    parsed = parse_watchdog_status(_status(boot="87654321-4321-8765-4321-876543218765"))
    assert not watchdog_status_is_ready(
        parsed, now_wall_s=100.0, expected_boot_id=BOOT, expected_epoch=3,
        epoch_started_wall_s=99.0,
    )


def test_nonzero_wheel_targets_and_unsafe_state_are_rejected():
    for value in (_status(zero="false"), _status(state="expired")):
        assert not watchdog_status_is_ready(
            parse_watchdog_status(value), now_wall_s=100.0,
            expected_boot_id=BOOT, expected_epoch=3, epoch_started_wall_s=99.0,
        )


def test_malformed_or_duplicate_status_fields_are_rejected():
    assert parse_watchdog_status("awaiting_command wheel_targets_zero=true sim=1 wall=2") is None
    duplicate = _status() + " wall=100.0"
    assert parse_watchdog_status(duplicate) is None
    assert parse_watchdog_status(_status(wall="nan")) is None
    assert parse_watchdog_status(_status(epoch="-1")) is None

def test_only_a_single_startup_scan_staleness_can_restart_freshness_window():
    assert can_wait_for_startup_scan_refresh(["scan_stale"])
    assert not can_wait_for_startup_scan_refresh(["scan_stale", "clock_stale"])
    assert not can_wait_for_startup_scan_refresh(["scan_invalid_or_unsynchronized"])
    assert not can_wait_for_startup_scan_refresh(["watchdog_not_fresh_or_safe"])
