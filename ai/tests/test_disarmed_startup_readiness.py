from dataclasses import replace
import pytest
from robot_aplus_rl.navigation_readiness import WatchdogStatus, can_wait_for_disarmed_startup_refresh


def status():return WatchdogStatus("awaiting_command",10.,1.,"boot",0,42,True)


def fields():
    return dict(status=status(),expected_boot_id="boot",expected_epoch=0,expected_process_id=42,
                epoch_started_wall_s=9.,now_wall_s=10.5,is_supervisor_created=False,
                final_publisher_count=0,clock_publisher_count=1,clock_rewinds=0,
                invalid_scan_count=0,is_watchdog_process_current=True)


@pytest.mark.parametrize("failures", [["scan_stale"],["clock_stale","odom_stale","tf_stale","watchdog_stale",
                         "tf_invalid_or_unsynchronized","watchdog_not_fresh_or_safe"]])
def test_startup_wait_does_not_authorize_old_data_or_relax_runtime_freshness(failures):
    from robot_aplus_rl.navigation_readiness import watchdog_status_is_ready
    assert can_wait_for_disarmed_startup_refresh(failures,**fields())
    assert not watchdog_status_is_ready(status(),now_wall_s=10.5,expected_boot_id="boot",
            expected_epoch=0,epoch_started_wall_s=9.,max_age_s=.3)


@pytest.mark.parametrize("change",[dict(is_supervisor_created=True),dict(final_publisher_count=1),
    dict(clock_publisher_count=0),dict(clock_publisher_count=2),dict(clock_rewinds=1),
    dict(invalid_scan_count=1),dict(is_watchdog_process_current=False),dict(expected_boot_id="old"),
    dict(expected_epoch=1),dict(expected_process_id=43),dict(status=None),
    dict(epoch_started_wall_s=11.),dict(now_wall_s=9.9)])
def test_startup_wait_requires_disarmed_same_identity_without_invalid_data(change):
    assert not can_wait_for_disarmed_startup_refresh(["clock_stale"],**(fields()|change))


@pytest.mark.parametrize("change", [dict(state="leased"),dict(state="simulator_stalled"),
 dict(state="watchdog_expired"),dict(state="emergency_stop"),dict(wheel_targets_zero=False)])
def test_startup_wait_cannot_clear_any_active_or_latched_safety_state(change):
    assert not can_wait_for_disarmed_startup_refresh(["watchdog_stale"],**(fields()|dict(status=replace(status(),**change))))


@pytest.mark.parametrize("failures",[[],["clock_invalid"],["watchdog_unsafe_state:simulator_stalled"],
 ["watchdog_stale","wheel_target_nonzero"],["unknown_fault"]])
def test_startup_wait_rejects_hard_or_unknown_faults(failures):
    assert not can_wait_for_disarmed_startup_refresh(failures,**fields())
