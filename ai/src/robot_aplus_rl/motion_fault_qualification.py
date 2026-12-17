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


def verify_scheduled_rotation_trace(rows: list[dict], schedule: dict) -> dict:
    """Verify native pose and wheel evidence for the scheduled free-body control."""
    boot_id, pid, epoch = (schedule[k] for k in ("boot_id", "watchdog_pid", "epoch"))
    deadline = schedule["deadline_ns"]
    relevant = [r for r in rows if (r.get("boot_id"), r.get("pid"), r.get("epoch"))
                == (boot_id, pid, epoch)]
    bindings = [r for r in relevant if r["event"] == "rotation_guard_bound"]
    if len(bindings) != 1 or bindings[0]["state"] != str(deadline):
        raise MotionFaultInconclusive("native rotation guard did not bind the scheduled deadline")
    first = bindings[0]["sequence"]
    samples = [r for r in relevant if r["event"] == "rotation_guard_pose"
               and r["sequence"] > first]
    if not samples or any(
        type(r.get("wheel_targets_zero")) is not bool
        or not all(type(r.get(k)) in (float, int) and math.isfinite(r[k]) for k in ("x", "y", "yaw"))
        for r in samples
    ):
        raise MotionFaultInconclusive("missing or invalid native rotation samples")
    if samples[0]["sim_ns"] != bindings[0]["sim_ns"] or any(
        b["sim_ns"] - a["sim_ns"] != 1_000_000
        or b["monotonic_ns"] <= a["monotonic_ns"]
        for a, b in zip(samples, samples[1:])
    ):
        raise MotionFaultInconclusive("native rotation samples are discontinuous")
    if any(r["event"] == "rotation_guard_latched" for r in relevant):
        raise MotionFaultInconclusive("independent rotation guard intervened")
    powered = [r for r in samples if not r["wheel_targets_zero"]]
    release_ns = round(schedule["motion_allowed_wall_s"] * 1e9)
    if not powered:
        raise MotionFaultInconclusive("native trace did not observe powered wheel targets")
    if powered[0]["monotonic_ns"] < release_ns or powered[-1]["monotonic_ns"] >= deadline:
        raise MotionFaultInconclusive("native powered wheel targets exceeded the scheduled release window")
    latches = [r for r in relevant if r["event"] == "scheduled_stop_latched"]
    if (len(latches) != 1 or latches[0]["state"] != str(deadline)
            or not 0 <= latches[0]["monotonic_ns"] - deadline <= 850_000_000):
        raise MotionFaultInconclusive("native scheduled stop was not latched within the stopping window")
    latch = latches[0]
    stopped = [r for r in samples if r["sequence"] > latch["sequence"]]
    if (not stopped or stopped[0]["sim_ns"] != latch["sim_ns"]
            or stopped[-1]["sim_ns"] - stopped[0]["sim_ns"] < 200_000_000
            or any(not r["wheel_targets_zero"] for r in stopped)):
        raise MotionFaultInconclusive("post-latch native zero targets lack continuous 200 ms coverage")
    competing_stops = {
        "source_deadline_latched", "watchdog_expired", "estop_request", "stop_request_received",
    }
    if any(r["event"] in competing_stops and first < r["sequence"] < stopped[0]["sequence"]
           for r in relevant):
        raise MotionFaultInconclusive("another stop preceded scheduled native zero evidence")
    anchor = samples[0]
    yaw_range = max(abs(math.remainder(r["yaw"] - anchor["yaw"], math.tau)) for r in samples)
    travel = max(math.hypot(r["x"] - anchor["x"], r["y"] - anchor["y"]) for r in samples)
    if yaw_range > ABSOLUTE_YAW_RAD or travel > ABSOLUTE_DISTANCE_M:
        raise MotionFaultInconclusive("native pose exceeded the absolute rotation-control envelope")
    return {
        "native_pose_samples": len(samples),
        "native_scheduled_latch_ns": latch["monotonic_ns"],
        "first_native_powered_observed_ns": powered[0]["monotonic_ns"],
        "last_native_powered_observed_ns": powered[-1]["monotonic_ns"],
        "first_native_zero_observed_ns": stopped[0]["monotonic_ns"],
        "native_sample_interval_ns": 1_000_000,
        "wheel_target_zero_span_sim_ns": stopped[-1]["sim_ns"] - stopped[0]["sim_ns"],
        "maximum_anchor_yaw_rad": yaw_range,
        "maximum_anchor_translation_m": travel,
    }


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
    early_source_deadline_ns: int | None = None
    observation_deadline_wall_s: float | None = None

    @property
    def is_early_detector_trial(self) -> bool:
        return self.early_source_deadline_ns is not None

    def __post_init__(self):
        if (not self.boot_id or type(self.epoch) is not int or self.epoch < 0
                or type(self.watchdog_pid) is not int or self.watchdog_pid <= 1
                or not all(math.isfinite(v) for v in (self.release_wall_s, self.deadline_wall_s))
                or abs(self.deadline_wall_s - self.release_wall_s - COMMAND_WINDOW_S) > 1e-6):
            raise ValueError("motion-fault window requires exact current identity and finite 1.5 s deadline")
        if self.is_early_detector_trial:
            if (type(self.early_source_deadline_ns) is not int
                    or not 0 < self.early_source_deadline_ns < 300_000_000
                    or type(self.observation_deadline_wall_s) not in (int, float)
                    or not math.isfinite(self.observation_deadline_wall_s)
                    or self.observation_deadline_wall_s <= self.deadline_wall_s):
                raise ValueError("early detector trial requires a separate later observation deadline")
        elif self.observation_deadline_wall_s is not None:
            raise ValueError("legacy fault trial uses its original observation deadline")

    def require_injection(self, now_wall_s: float, plateau: dict | None, *,
            has_owner: bool, has_live_abort: bool, has_deadline_ack: bool,
            has_pidfd_identity: bool) -> None:
        latest_injection_s = .9 if self.is_early_detector_trial else LATEST_INJECTION_S
        observation_cutoff = (self.observation_deadline_wall_s if self.is_early_detector_trial
                              else self.deadline_wall_s - COMMAND_DRAIN_S)
        if (self.fault_wall_s is not None or not all((has_owner, has_live_abort,
                has_deadline_ack, has_pidfd_identity))
                or not self.release_wall_s <= now_wall_s <= self.release_wall_s + latest_injection_s
                or now_wall_s + STOP_TIME_S > observation_cutoff + 1e-9
                or plateau is None
                or not 0 <= now_wall_s - plateau["checked_wall_s"] <= .050):
            raise MotionFaultInconclusive("no current plateau/owner/abort/pidfd proof within injection window")

    def mark_injection(self, wall_s: float) -> None:
        if self.fault_wall_s is not None:
            raise RuntimeError("only one bridge fault may be injected")
        latest_injection_s = .9 if self.is_early_detector_trial else LATEST_INJECTION_S
        if not self.release_wall_s <= wall_s <= self.release_wall_s + latest_injection_s:
            raise MotionFaultInconclusive("injection boundary expired; no late signal permitted")
        self.fault_wall_s = wall_s

    def require_progress(self, status, failures: list[str], *, now_wall_s: float) -> None:
        if (status is None or status.boot_id != self.boot_id or status.epoch != self.epoch
                or status.process_id != self.watchdog_pid
                or not -.000002 <= now_wall_s - status.source_wall_s <= .300):
            raise RuntimeError("motion-fault current downstream identity/epoch/freshness lost")
        allowed = {"wheel_target_nonzero"}
        expected_stop = "source_deadline" if self.is_early_detector_trial else "expired"
        if self.fault_wall_s is not None and self.has_suspension_confirmed and status.state == expected_stop:
            if status.source_wall_s < self.fault_wall_s or not status.wheel_targets_zero:
                raise RuntimeError("expected expiry must be after injection with zero wheel targets")
            allowed.add(f"watchdog_unsafe_state:{expected_stop}")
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
            required_end_sim_s = metrics[key] + DWELL_SIM_S
            window = [r for r in stream if metrics[key] <= r[0] <= required_end_sim_s + .05]
            if len(window) < 4 or window[-1][0] + 1e-9 < required_end_sim_s:
                return None
            # The extra 50 ms is only sampling-boundary tolerance. Report the
            # first observed sample that completes the required 200 ms dwell.
            completion = next((r for r in window if r[0] + 1e-9 >= required_end_sim_s), None)
            if completion is None:
                return None
            ends.append(completion[1])
        completed = max(ends)
        cutoff = (self.observation_deadline_wall_s if self.is_early_detector_trial
                  else self.deadline_wall_s - COMMAND_DRAIN_S)
        if completed >= cutoff:
            raise MotionFaultInconclusive("complete physical dwell was truncated by the observation cutoff")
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
        supervisor_events: list[dict], completed_wall_s: float, stop_metrics: dict,
        source_deadline_ns: int | None = None) -> dict:
    if window.fault_wall_s is None or not window.has_suspension_confirmed:
        raise MotionFaultInconclusive("bridge suspension was not independently confirmed")
    if source_deadline_ns is not None:
        return _verify_source_deadline_stop(
            window, watchdog_events, supervisor_events, completed_wall_s, stop_metrics,
            source_deadline_ns,
        )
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



def _verify_source_deadline_stop(window, watchdog_events, supervisor_events, completed_wall_s,
                                 stop_metrics, source_deadline_ns):
    if type(source_deadline_ns) is not int or not 0 < source_deadline_ns < 300_000_000:
        raise ValueError("invalid early source deadline")
    origin = round(window.fault_wall_s * 1e9)
    end = round(completed_wall_s * 1e9)
    owned = [
        row for row in watchdog_events
        if (row.get("boot_id"), row.get("pid"), row.get("epoch"), row.get("clock"))
        == (window.boot_id, window.watchdog_pid, window.epoch, "CLOCK_MONOTONIC")
    ]
    latches = [row for row in owned if row["event"] == "source_deadline_latched"]
    zeros = [row for row in owned if row["event"] == "source_deadline_targets_zero"]
    if len(latches) != 1 or len(zeros) != 1:
        raise MotionFaultInconclusive("missing unique native detector latch and effective zero")
    latch, zero = latches[0], zeros[0]
    if not origin <= latch["monotonic_ns"] <= zero["monotonic_ns"] <= end:
        raise MotionFaultInconclusive("detector and wheel-zero evidence are outside fault and dwell")
    if zero["monotonic_ns"] - origin > round(STOP_TIME_S * 1e9):
        raise MotionFaultInconclusive("detector wheel-zero evidence exceeded the stopping window")
    accepted = [row for row in owned if row["event"] == "source_command_accepted"]
    if (not accepted or accepted[-1]["monotonic_ns"] > origin
            or type(accepted[-1].get("source_stamp_monotonic_ns")) is not int
            or not 0 < accepted[-1]["source_stamp_monotonic_ns"] <= accepted[-1]["monotonic_ns"]
            or latch["monotonic_ns"] - accepted[-1]["source_stamp_monotonic_ns"] < source_deadline_ns):
        raise MotionFaultInconclusive("last accepted source command does not establish clean deadline expiry")
    zero_wall_s = zero["monotonic_ns"] / 1e9
    zero_sim_ns = zero.get("sim_ns")
    if type(zero_sim_ns) is not int:
        raise MotionFaultInconclusive("native wheel-zero marker lacks a simulation timestamp")
    stopped_ground_sim_ns = round(stop_metrics["confirmed_stopped_ground_sim"] * 1e9)
    # Ground-truth status wall time is captured at CommandWatchdog::PreUpdate entry,
    # while its pose/target state is published after ZeroWheelTargets in that update.
    # Compare that channel by simulation step; retain CLOCK_MONOTONIC ordering for
    # independently received odometry, whose timestamp is sampled after the update.
    if stopped_ground_sim_ns < zero_sim_ns:
        raise MotionFaultInconclusive("ground-truth stop preceded native wheel zero by simulation step")
    if window.fault_wall_s + stop_metrics["stop_odom_wall_s"] < zero_wall_s:
        raise MotionFaultInconclusive("odometry stop preceded effective native wheel zero")
    competing = {
        "watchdog_expired", "estop_request", "stop_request_received", "scheduled_stop_drain",
        "scheduled_stop_latched", "rotation_guard_latched",
    }
    for stream, native in ((watchdog_events, True), (supervisor_events, False)):
        for row in stream:
            if row.get("event") not in competing:
                continue
            if (row.get("boot_id") != window.boot_id or row.get("clock") != "CLOCK_MONOTONIC"
                    or (native and (row.get("pid"), row.get("epoch"))
                        != (window.watchdog_pid, window.epoch))):
                raise MotionFaultInconclusive("competing stop trace identity cannot be reconciled")
            if row["monotonic_ns"] <= end:
                raise MotionFaultInconclusive("another stop acted before complete physical dwell")
    return {
        "primary_stop_source": "source_deadline",
        "last_native_source_command": accepted[-1],
        "native_source_deadline_latch": latch,
        "native_effective_wheel_zero": zero,
        "complete_dwell_wall_s": completed_wall_s,
    }


def verify_bridge_loss_wheel_trace(rows: list[dict], attribution: dict) -> None:
    zero = attribution["native_effective_wheel_zero"]
    origin = round(attribution["complete_dwell_wall_s"] * 1e9)
    identity = tuple(zero[key] for key in ("boot_id", "pid", "epoch"))
    samples = [r for r in rows if r["event"] == "rotation_guard_pose"
               and tuple(r.get(k) for k in ("boot_id", "pid", "epoch")) == identity]
    before = [r for r in samples if r["sequence"] < zero["sequence"]]
    after = [r for r in samples if r["sequence"] >= zero["sequence"]]
    # The trace writes same-step pose and target state just before the zero marker.
    if before and before[-1]["sim_ns"] == zero["sim_ns"]:
        after.insert(0, before.pop())
    if (not before or before[-1]["wheel_targets_zero"] is not False or not after
            or after[0]["sim_ns"] != zero["sim_ns"] or after[-1]["monotonic_ns"] < origin
            or any(r["wheel_targets_zero"] is not True for r in after)
            or any(b["sim_ns"] - a["sim_ns"] != 1_000_000 for a, b in zip(samples, samples[1:]))):
        raise MotionFaultInconclusive("no continuous powered-to-zero native target evidence through dwell")
