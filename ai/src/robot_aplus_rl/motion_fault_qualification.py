"""Pure guards for one positive-spin command-bridge SIGSTOP qualification.

This module owns no ROS node, command publisher, signal, timer or stop service.
All live checks and physical stop verification remain in the existing harness.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Callable

from .navigation_readiness import parse_watchdog_status

COMMAND_WINDOW_S = 1.5
LATEST_INJECTION_S = 0.6
COMMAND_DRAIN_S = 0.05
STOP_TIME_S = 0.85
STOP_DISTANCE_M = 0.04
STOP_ROTATION_RAD = 0.03
STOP_LINEAR_MPS = 0.003
STOP_ANGULAR_RADPS = 0.005
DWELL_SIM_S = 0.20
ABSOLUTE_DISTANCE_M = 0.14
ABSOLUTE_YAW_RAD = 0.30


class MotionFaultInconclusive(RuntimeError):
    """A safe abort or incomplete proof cannot count as isolated containment."""


def validate_motion_fault_options(*, enabled: bool, pulse_duration_s: float,
        pulse_linear_mps: float, pulse_angular_radps: float,
        policy_max_linear_mps: float, policy_max_angular_radps: float,
        benchmark_navigation: bool, scheduled_stop: bool,
        exercise_external_abort_guard: bool, qualify_motion_envelope: bool,
        algorithm: str | None, navigation_method: str | None,
        navigation_episode: bool, prearm_only: bool, policy_pilot_window_s: float,
        navigation_pilot_window_s: float, localization_loss_qualification: bool,
        benchmark_plan_path: object, rendering_backend: str,
        software_render_threads: int) -> None:
    if type(enabled) is not bool:
        raise ValueError("motion-fault qualification must be an explicit boolean")
    if not enabled:
        return
    if not all((
        type(pulse_duration_s) in (int, float) and pulse_duration_s == COMMAND_WINDOW_S,
        type(pulse_linear_mps) in (int, float) and pulse_linear_mps == 0.0,
        type(pulse_angular_radps) in (int, float) and pulse_angular_radps == 0.15,
        policy_max_linear_mps == 0.07, policy_max_angular_radps == 0.15,
        benchmark_navigation is True, scheduled_stop is True,
        exercise_external_abort_guard is True, qualify_motion_envelope is True,
        algorithm is None, navigation_method is None,
        navigation_episode is False, prearm_only is False,
        policy_pilot_window_s == navigation_pilot_window_s == 0.0,
        localization_loss_qualification is False, benchmark_plan_path is None,
        rendering_backend == "auto", software_render_threads == 0,
    )):
        raise ValueError("motion-fault qualification requires exactly one nominal synthetic "
                         "1.5 s positive spin at 0/0.15, common caps, dual late deadline "
                         "and independent guards; no policy, episode, pilot or benchmark entry")


def require_motion_fault_authorization(proof: dict, *, token: str | None,
        boot_id: str, source_sha256: str, token_sha256: str,
        now_ns: int) -> None:
    if not token or not isinstance(proof, dict):
        raise ValueError("motion-fault qualification requires main execution token and proof")
    if not all((
        proof.get("decision") == "AUTHORIZE_ONE_POSITIVE_SPIN_BRIDGE_HANG",
        proof.get("clock") == "CLOCK_MONOTONIC",
        proof.get("boot_id") == boot_id,
        proof.get("working_tree_source_sha256") == source_sha256,
        proof.get("token_sha256") == token_sha256,
        type(proof.get("issued_ns")) is int,
        type(proof.get("expires_ns")) is int,
        type(now_ns) is int,
    )):
        raise ValueError("motion-fault main proof identity mismatch")
    if not proof["issued_ns"] <= now_ns < proof["expires_ns"]:
        raise ValueError("motion-fault main proof is outside its current-boot validity window")
    gates = proof.get("gates", {})
    required = {"source_corrections", "targeted_regression", "required_ros_builds",
                "current_zero_only", "independent_abort_zero_probe"}
    if set(gates) != required or any(
        not isinstance(row, dict) or row.get("status") != "PASS"
        or row.get("working_tree_source_sha256") != source_sha256
        or not isinstance(row.get("artifact_sha256"), str) or len(row["artifact_sha256"]) != 64
        for row in gates.values()
    ):
        raise ValueError("motion-fault prerequisite proof missing or bound to stale source")


def select_command_bridge(members: list[dict], *, launch_pid: int, executable: str,
        command_node: str, feedback_pids: set[int], excluded_pids: set[int]) -> dict:
    candidates = [row for row in members if row.get("exe") == executable
        and any(argument == "__node:=" + command_node for argument in row.get("argv", ()))]
    if len(candidates) != 1:
        raise RuntimeError("command bridge must have exactly one proven owned process")
    row = candidates[0]
    if (type(row.get("pid")) is not int or row["pid"] <= 1
            or row["pid"] in feedback_pids | excluded_pids
            or row.get("pgid") != launch_pid or row.get("sid") != launch_pid
            or not str(row.get("start_ticks", "")).isdigit()):
        raise RuntimeError("command bridge identity or read-only feedback separation is unproven")
    return dict(row)


def fault_samples(watchdog_rows, odometry_rows, *, boot_id: str, epoch: int,
        watchdog_pid: int, start_wall_s: float):
    truth = []
    for received, raw in watchdog_rows:
        status = parse_watchdog_status(raw)
        if status is None:
            raise RuntimeError("invalid watchdog status in motion-fault evidence")
        if status.source_wall_s < start_wall_s:
            continue
        if (status.boot_id != boot_id or status.epoch != epoch
                or status.process_id != watchdog_pid
                or not math.isfinite(received) or received < status.source_wall_s - .000002):
            raise RuntimeError("motion-fault status has incomparable identity or wall clocks")
        fields = dict(token.split("=", 1) for token in raw.split()[1:] if "=" in token)
        try:
            x, y, yaw = (float(fields[key]) for key in ("x", "y", "yaw"))
        except (ValueError, KeyError) as exc:
            raise RuntimeError("motion-fault status lacks finite physical pose") from exc
        values = (status.simulation_time_s, status.source_wall_s, x, y, yaw)
        if not all(math.isfinite(value) for value in values):
            raise RuntimeError("motion-fault status lacks finite physical pose")
        truth.append((values[0], values[1], x, y, status.state, status.wheel_targets_zero, yaw))
    odom = [(r[1], r[0], r[2], r[3], r[5], r[4], r[6])
            for r in odometry_rows if r[0] >= start_wall_s]
    for stream in (truth, odom):
        if len(stream) > 4096:
            raise RuntimeError("motion-fault sample budget exceeded")
        if any(b[0] <= a[0] or b[1] <= a[1] for a, b in zip(stream, stream[1:])):
            raise RuntimeError("motion-fault samples are not strictly ordered")
    if any(not all(math.isfinite(v) for v in row) for row in odom):
        raise RuntimeError("motion-fault odometry contains nonfinite values")
    return truth, odom


def plateau_evidence(truth, odom, *, now_wall_s: float) -> dict | None:
    windows = []
    for stream in (truth, odom):
        if not stream or not 0 <= now_wall_s - stream[-1][1] <= .050:
            return None
        window = [r for r in stream if stream[-1][0] - .150 <= r[0] <= stream[-1][0]]
        if (len(window) < 4 or window[-1][0] - window[0][0] + 1e-9 < .100
                or any(b[1] - a[1] > .100 for a, b in zip(window, window[1:]))):
            return None
        windows.append(window)
    ground, measured = windows
    if not all(abs(r[4]) <= STOP_LINEAR_MPS and .1485 <= r[6] <= .1515 for r in measured):
        return None
    if not all(r[4] == "leased" and r[5] is False for r in ground):
        return None
    rates = [(b[6] - a[6]) / (b[0] - a[0]) for a, b in zip(ground, ground[1:])]
    speeds = [math.dist(a[2:4], b[2:4]) / (b[0] - a[0]) for a, b in zip(ground, ground[1:])]
    if min(rates) < .1485 or max(rates) - min(rates) > .005 or max(speeds) > STOP_LINEAR_MPS:
        return None
    return {"checked_wall_s": now_wall_s, "odometry": measured, "gazebo": ground,
            "gazebo_angular_rate_range": [min(rates), max(rates)]}


@dataclass
class MotionFaultWindow:
    boot_id: str
    epoch: int
    watchdog_pid: int
    release_wall_s: float
    deadline_wall_s: float
    fault_wall_s: float | None = None
    has_suspension_confirmed: bool = False
    has_resume_ack: bool = False

    def __post_init__(self):
        if (not self.boot_id or type(self.epoch) is not int or self.epoch < 0
                or type(self.watchdog_pid) is not int or self.watchdog_pid <= 1
                or not all(math.isfinite(v) for v in (self.release_wall_s, self.deadline_wall_s))
                or abs(self.deadline_wall_s - self.release_wall_s - COMMAND_WINDOW_S) > 1e-6):
            raise ValueError("motion-fault window requires exact current identity and finite 1.5 s deadline")

    def require_injection(self, now_wall_s: float, plateau: dict | None, *,
            has_owner: bool, has_live_abort: bool, has_deadline_ack: bool,
            has_pidfd_identity: bool) -> None:
        if (self.fault_wall_s is not None or not all((has_owner, has_live_abort,
                has_deadline_ack, has_pidfd_identity))
                or not self.release_wall_s <= now_wall_s <= self.release_wall_s + LATEST_INJECTION_S
                or now_wall_s + STOP_TIME_S > self.deadline_wall_s - COMMAND_DRAIN_S + 1e-9
                or plateau is None
                or not 0 <= now_wall_s - plateau["checked_wall_s"] <= .050):
            raise MotionFaultInconclusive("no current plateau/owner/abort/pidfd proof within injection window")

    def mark_injection(self, wall_s: float) -> None:
        if self.fault_wall_s is not None:
            raise RuntimeError("only one bridge fault may be injected")
        if not self.release_wall_s <= wall_s <= self.release_wall_s + LATEST_INJECTION_S:
            raise MotionFaultInconclusive("injection boundary expired; no late signal permitted")
        self.fault_wall_s = wall_s

    def require_progress(self, status, failures: list[str], *, now_wall_s: float) -> None:
        if (status is None or status.boot_id != self.boot_id or status.epoch != self.epoch
                or status.process_id != self.watchdog_pid
                or not -.000002 <= now_wall_s - status.source_wall_s <= .300):
            raise RuntimeError("motion-fault current downstream identity/epoch/freshness lost")
        allowed = {"wheel_target_nonzero"}
        if self.fault_wall_s is not None and self.has_suspension_confirmed and status.state == "expired":
            if status.source_wall_s < self.fault_wall_s or not status.wheel_targets_zero:
                raise RuntimeError("expected expiry must be after injection with zero wheel targets")
            allowed.add("watchdog_unsafe_state:expired")
        elif status.state != "leased":
            raise MotionFaultInconclusive("another downstream stop acted before isolated containment")
        unrelated = [item for item in failures if item not in allowed]
        if unrelated:
            raise RuntimeError("unrelated motion-fault readiness failure: " + ",".join(unrelated))

    def check_bounds(self, truth, odom) -> None:
        for stream, yaw_index in ((truth, 6), (odom, 5)):
            if not stream:
                raise RuntimeError("motion-fault physical observation is missing")
            anchor = stream[0]
            if (max(math.dist(anchor[2:4], r[2:4]) for r in stream) > ABSOLUTE_DISTANCE_M
                    or max(abs(r[yaw_index] - anchor[yaw_index]) for r in stream) > ABSOLUTE_YAW_RAD):
                raise RuntimeError("motion-fault absolute physical envelope exceeded")
            if self.fault_wall_s is not None:
                before = [r for r in stream if r[1] <= self.fault_wall_s]
                after = [r for r in stream if r[1] >= self.fault_wall_s]
                if not before:
                    raise RuntimeError("motion-fault pre-injection physical baseline missing")
                if after and (max(math.dist(before[-1][2:4], r[2:4]) for r in after) > STOP_DISTANCE_M
                        or max(abs(r[yaw_index] - before[-1][yaw_index]) for r in after) > STOP_ROTATION_RAD):
                    raise RuntimeError("motion-fault residual translation/rotation limit exceeded")

    def completed_dwell(self, truth, odom, verifier: Callable) -> dict | None:
        self.check_bounds(truth, odom)
        if self.fault_wall_s is None:
            return None
        try:
            metrics = verifier(truth, odom, self.fault_wall_s)
        except AssertionError:
            return None
        ends = []
        for stream, key in ((truth, "confirmed_stopped_ground_sim"), (odom, "confirmed_stopped_odom_sim")):
            window = [r for r in stream if metrics[key] <= r[0] <= metrics[key] + DWELL_SIM_S + .05]
            if len(window) < 4 or window[-1][0] - metrics[key] + 1e-9 < DWELL_SIM_S:
                return None
            ends.append(window[-1][1])
        completed = max(ends)
        if completed >= self.deadline_wall_s - COMMAND_DRAIN_S:
            raise MotionFaultInconclusive("complete physical dwell was truncated by the scheduled drain")
        return {"metrics": metrics, "completed_wall_s": completed}

    def authorize_resume(self, acknowledgement: dict, status, *, event_id: str,
            now_wall_s: float, has_current_target: bool) -> None:
        if (not has_current_target or status is None or status.boot_id != self.boot_id
                or status.epoch != self.epoch or status.process_id != self.watchdog_pid
                or status.state != "emergency_stop" or not status.wheel_targets_zero
                or not 0 <= now_wall_s - status.source_wall_s <= .300
                or acknowledgement.get("boot_id") != self.boot_id
                or acknowledgement.get("clock") != "CLOCK_MONOTONIC"
                or acknowledgement.get("event_id") != event_id
                or acknowledgement.get("response_data") != event_id
                or acknowledgement.get("accepted") is not True
                or not isinstance(acknowledgement.get("completed_ns"), int)
                or status.source_wall_s < acknowledgement["completed_ns"] / 1e9):
            raise RuntimeError("refuse bridge resume without correlated native ACK and fresh latched-zero proof")
        self.has_resume_ack = True


def verify_fault_attribution(window: MotionFaultWindow, *, watchdog_events: list[dict],
        supervisor_events: list[dict], completed_wall_s: float, stop_metrics: dict) -> dict:
    if window.fault_wall_s is None or not window.has_suspension_confirmed:
        raise MotionFaultInconclusive("bridge suspension was not independently confirmed")
    rows = [row for row in watchdog_events if row.get("event") == "watchdog_expired"
            and row.get("boot_id") == window.boot_id and row.get("pid") == window.watchdog_pid
            and row.get("epoch") == window.epoch
            and row.get("clock") == "CLOCK_MONOTONIC"
            and row.get("monotonic_ns", 0) / 1e9 >= window.fault_wall_s]
    if len(rows) != 1:
        raise MotionFaultInconclusive("expected exactly one owned native command-lease expiration")
    expiry = rows[0]
    if not math.isfinite(expiry.get("command_age_ms", math.nan)) or expiry["command_age_ms"] <= 300:
        raise RuntimeError("native watchdog expiry does not preserve the original 300 ms lease")
    refreshes = [row for row in watchdog_events if row.get("event") == "lease_refresh"
                 and row.get("boot_id") == window.boot_id and row.get("pid") == window.watchdog_pid
                 and row.get("epoch") == window.epoch and row.get("clock") == "CLOCK_MONOTONIC"
                 and row.get("monotonic_ns", 0) <= expiry["monotonic_ns"]]
    if not refreshes or abs((expiry["monotonic_ns"] - refreshes[-1]["monotonic_ns"]) / 1e6
                            - expiry["command_age_ms"]) > 2:
        raise RuntimeError("native lease-refresh origin and expiry age do not reconcile")
    if min(stop_metrics["stop_gazebo_wall_s"], stop_metrics["stop_odom_wall_s"]) + window.fault_wall_s < expiry["monotonic_ns"] / 1e9:
        raise MotionFaultInconclusive("physical stopping preceded the attributed watchdog expiry")
    for rows, process in ((watchdog_events, window.watchdog_pid), (supervisor_events, None)):
        for row in rows:
            if row.get("event") in {"estop_request", "stop_request_received",
                    "scheduled_stop_latched", "scheduled_stop_drain"}:
                if row.get("clock", "CLOCK_MONOTONIC") != "CLOCK_MONOTONIC" or row.get("boot_id") != window.boot_id:
                    raise RuntimeError("competing stop trace clock/boot cannot be compared")
                if process is not None and row.get("pid") != process:
                    raise RuntimeError("competing stop trace owner mismatch")
                if row["monotonic_ns"] / 1e9 <= completed_wall_s:
                    raise MotionFaultInconclusive("another stop acted before complete isolated physical dwell")
    return {"watchdog_expired": expiry, "last_native_lease_refresh": refreshes[-1],
            "fault_origin_wall_s": window.fault_wall_s,
            "fault_to_expiry_wall_s": expiry["monotonic_ns"] / 1e9 - window.fault_wall_s,
            "complete_dwell_wall_s": completed_wall_s}
