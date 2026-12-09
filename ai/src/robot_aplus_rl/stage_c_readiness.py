from __future__ import annotations

from dataclasses import dataclass
import math
import re


def parse_lifecycle_state(return_code: int, stdout: str, stderr: str = "") -> str:
    output = re.sub(r"\x1b\[[0-9;]*m", "", f"{stdout}\n{stderr}")
    lines = [line.strip().lower() for line in output.splitlines() if line.strip()]
    state_line = next((line for line in reversed(lines)
                       if re.fullmatch(r"(unconfigured|inactive|active|finalized)\s+\[\d+\]", line)), "")
    if return_code == 0 and state_line == "active [3]":
        return "active"
    return state_line or f"query_exit_{return_code}: " + " ".join(lines[-3:])


def transform_stamp_is_valid(
    stamp_sim_s: float | None,
    current_sim_s: float | None,
    *,
    max_age_s: float = 0.300,
    max_future_s: float = 0.000002,
) -> bool:
    if (stamp_sim_s is None or current_sim_s is None
            or not math.isfinite(stamp_sim_s) or not math.isfinite(current_sim_s)
            or not math.isfinite(max_age_s) or not math.isfinite(max_future_s)
            or max_age_s < 0.0 or max_future_s < 0.0):
        return False
    age_s = current_sim_s - stamp_sim_s
    return -max_future_s <= age_s <= max_age_s


def can_wait_for_startup_scan_refresh(failures: list[str]) -> bool:
    # A single stale scan during startup may recover. The caller still requires a
    # complete uninterrupted stability window before allowing explicit arming.
    return failures == ["scan_stale"]


def can_wait_for_disarmed_startup_refresh(
    failures: list[str], *, status: WatchdogStatus | None,
    expected_boot_id: str, expected_epoch: int, expected_process_id: int,
    epoch_started_wall_s: float, now_wall_s: float,
    is_supervisor_created: bool, final_publisher_count: int,
    clock_publisher_count: int, clock_rewinds: int, invalid_scan_count: int,
    is_watchdog_process_current: bool,
) -> bool:
    """Wait disarmed, never authorize on stale data or recover an active session.

    Model/render startup may interrupt several streams together. Only before
    the final publisher exists, retain the bounded startup deadline and restart
    the entire strict two-second freshness window. Runtime freshness validation,
    clock epochs, explicit arm and all armed watchdog behavior remain unchanged.
    """
    allowed = {
        "clock_stale", "scan_stale", "odom_stale", "tf_stale", "watchdog_stale",
        "tf_invalid_or_unsynchronized", "scan_invalid_or_unsynchronized",
        "odometry_invalid_or_unsynchronized", "watchdog_not_fresh_or_safe",
    }
    return bool(
        failures and set(failures) <= allowed
        and is_supervisor_created is False and final_publisher_count == 0
        and clock_publisher_count == 1 and clock_rewinds == 0
        and invalid_scan_count == 0 and is_watchdog_process_current is True
        and status is not None and status.boot_id == expected_boot_id
        and status.epoch == expected_epoch and status.process_id == expected_process_id
        and status.state in {"awaiting_command", "zero_only"}
        and status.wheel_targets_zero is True
        and math.isfinite(now_wall_s) and math.isfinite(epoch_started_wall_s)
        and epoch_started_wall_s <= status.source_wall_s <= now_wall_s + .000002
    )


def nav2_goal_may_be_published(
    *, supervisor_armed: bool, downstream_armed: bool, fresh_post_arm_inputs: bool,
) -> bool:
    return supervisor_armed and downstream_armed and fresh_post_arm_inputs


@dataclass(frozen=True)
class WatchdogStatus:
    state: str
    source_wall_s: float
    simulation_time_s: float
    boot_id: str
    epoch: int
    process_id: int
    wheel_targets_zero: bool


def parse_watchdog_status(value: str) -> WatchdogStatus | None:
    tokens = value.split()
    if not tokens:
        return None

    fields: dict[str, str] = {}
    for token in tokens[1:]:
        if "=" not in token:
            return None
        key, field_value = token.split("=", 1)
        if not key or not field_value or key in fields:
            return None
        fields[key] = field_value

    required = {"wall", "sim", "boot", "epoch", "pid", "wheel_targets_zero"}
    if not required.issubset(fields):
        return None
    if fields["wheel_targets_zero"] not in {"true", "false"}:
        return None

    try:
        source_wall_s = float(fields["wall"])
        simulation_time_s = float(fields["sim"])
        epoch = int(fields["epoch"])
        process_id = int(fields["pid"])
    except ValueError:
        return None

    if (
        not math.isfinite(source_wall_s)
        or not math.isfinite(simulation_time_s)
        or source_wall_s <= 0.0
        or simulation_time_s < 0.0
        or epoch < 0
        or process_id <= 0
        or not fields["boot"]
    ):
        return None

    return WatchdogStatus(
        state=tokens[0],
        source_wall_s=source_wall_s,
        simulation_time_s=simulation_time_s,
        boot_id=fields["boot"],
        epoch=epoch,
        process_id=process_id,
        wheel_targets_zero=fields["wheel_targets_zero"] == "true",
    )


def watchdog_status_is_ready(
    status: WatchdogStatus | None,
    *,
    now_wall_s: float,
    expected_boot_id: str,
    expected_epoch: int | None,
    epoch_started_wall_s: float,
    max_age_s: float = 0.300,
    future_tolerance_s: float = 0.000002,
) -> bool:
    if status is None or expected_epoch is None:
        return False
    if status.boot_id != expected_boot_id or status.epoch != expected_epoch:
        return False
    if status.state not in {"awaiting_command", "zero_only"}:
        return False
    if not status.wheel_targets_zero or status.source_wall_s < epoch_started_wall_s:
        return False
    age_s = now_wall_s - status.source_wall_s
    return -future_tolerance_s <= age_s <= max_age_s
