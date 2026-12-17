"""Deterministic Stage C point-goal episode rules and metric-only history."""
from __future__ import annotations
from bisect import bisect_right
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
import math
import time

from robot_aplus_rl.navigation_readiness import WatchdogStatus, parse_watchdog_status


def _timestamp_ns(value: float, name: str) -> int:
    if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
        raise ValueError(f"{name} must be finite non-negative time")
    return round(value * 1_000_000_000)


class EpisodeFeedbackHistory:
    """Validate every retained row at original receipt; never authorize control."""
    def __init__(self, arm_event: Mapping[str, object], *, expected_boot_id: str,
                 expected_epoch: int, expected_process_id: int,
                 timeout_sim_s: float = 120.0, is_zero_only: bool = False) -> None:
        self.is_zero_only = is_zero_only
        self.start_sim_s = benchmark_arm_sim_time_s_from_event(
            arm_event, expected_boot_id=expected_boot_id, expected_epoch=expected_epoch,
            expected_process_id=expected_process_id)
        self.arm_ns = arm_event["monotonic_ns"]
        self.expected_boot_id = expected_boot_id
        self.expected_epoch = expected_epoch
        self.expected_process_id = expected_process_id
        self.timeout_sim_s = timeout_sim_s
        self.previous_sim_ns = arm_event["sim_ns"]
        self.previous_source_ns = self.arm_ns
        self.previous_receipt_ns = self.arm_ns
        self.has_status = False
        self.has_timeout = False

    def validate(self, receipt: float, raw: str, *, allow_timeout: bool = True) -> WatchdogStatus | None:
        receipt_ns = _timestamp_ns(receipt, "episode feedback receipt")
        if receipt_ns <= 0:
            raise ValueError("episode feedback receipt must be positive monotonic time")
        if receipt_ns < self.arm_ns and not self.has_status:
            return None
        status = parse_watchdog_status(raw)
        if status is None:
            raise ValueError("malformed post-arm episode feedback")
        if (status.boot_id != self.expected_boot_id or status.epoch != self.expected_epoch
                or status.process_id != self.expected_process_id):
            raise ValueError("post-arm episode feedback identity changed")
        source_ns = _timestamp_ns(status.source_wall_s, "episode feedback source")
        if source_ns < self.arm_ns and not self.has_status:
            return None  # Queued pre-arm payload cannot establish the origin.
        if not -2_000 <= receipt_ns - source_ns <= 300_000_000:
            raise ValueError("post-arm episode feedback was stale or future at receipt")
        if source_ns < self.previous_source_ns or receipt_ns < self.previous_receipt_ns:
            raise ValueError("episode feedback source or receipt time rewound")
        if self.is_zero_only and not status.wheel_targets_zero:
            raise ValueError("nonzero historical wheel target in zero-only episode")
        sim_ns = _timestamp_ns(status.simulation_time_s, "episode feedback simulation stamp")
        if not 0 <= sim_ns - self.previous_sim_ns <= 300_000_000:
            raise ValueError("post-arm episode feedback observed sample gap is invalid")
        if status.state == "episode_timeout" and allow_timeout:
            if not watchdog_episode_timeout_is_valid(
                    status, now_wall_s=receipt, expected_boot_id=self.expected_boot_id,
                    expected_epoch=self.expected_epoch, expected_process_id=self.expected_process_id,
                    episode_start_sim_s=self.start_sim_s, timeout_sim_s=self.timeout_sim_s):
                raise ValueError("invalid downstream episode timeout")
        elif status.state != "leased" or self.has_timeout:
            raise ValueError("post-arm episode feedback state is invalid")
        return status

    def accept(self, receipt: float, raw: str, *, allow_timeout: bool = True) -> WatchdogStatus | None:
        status = self.validate(receipt, raw, allow_timeout=allow_timeout)
        if status is not None:
            self.previous_sim_ns = _timestamp_ns(status.simulation_time_s, "feedback simulation stamp")
            self.previous_source_ns = _timestamp_ns(status.source_wall_s, "feedback source")
            self.previous_receipt_ns = _timestamp_ns(receipt, "feedback receipt")
            self.has_status = True
            self.has_timeout = status.state == "episode_timeout"
        return status

    def pilot_terminal_timing(self, *, deadline_ns: int,
                              accepted_wall_s: float) -> EpisodeTerminalTiming:
        """Describe the last accepted pose within the scheduled pilot window."""
        if not self.has_status or self.previous_receipt_ns >= deadline_ns:
            raise ValueError("pilot deadline requires pre-deadline pose evidence")
        if not -2_000 <= deadline_ns - self.previous_source_ns <= 300_000_000:
            raise ValueError("pilot pose evidence is stale or future at the deadline")
        return EpisodeTerminalTiming(
            self.arm_ns / 1e9, self.previous_receipt_ns / 1e9,
            accepted_wall_s, self.previous_source_ns / 1e9)


@dataclass(frozen=True)
class EpisodeFeedbackStart:
    watchdog_row_index: int
    contact_row_index: int
    first_status: WatchdogStatus
    arm_wall_s: float


def require_preparation_contacts_clear(contact_rows: Sequence[tuple], *,
                                       arm_wall_s: float | None = None) -> None:
    """Unexpected observed preparation contacts latch until the attempt is rejected."""
    arm_ns = None if arm_wall_s is None else _timestamp_ns(arm_wall_s, "native arm")
    previous_ns = 0
    for row in contact_rows:
        if len(row) < 6:
            raise ValueError("episode contact must include receipt and classification")
        receipt_ns = _timestamp_ns(row[0], "episode contact receipt")
        if receipt_ns <= 0 or receipt_ns < previous_ns:
            raise ValueError("episode contact receipt must be positive and ordered")
        previous_ns = receipt_ns
        if row[-1] and (arm_ns is None or receipt_ns < arm_ns):
            raise ValueError("unexpected robot contact was observed during preparation")


def select_episode_feedback_start(
    watchdog_rows: Sequence[tuple[float, str]], contact_rows: Sequence[tuple],
    arm_event: Mapping[str, object], *, expected_boot_id: str,
    expected_epoch: int, expected_process_id: int, is_zero_only: bool = False,
) -> EpisodeFeedbackStart:
    """Retain observed post-arm metric history; current freshness is independent."""
    history = EpisodeFeedbackHistory(arm_event, expected_boot_id=expected_boot_id,
                                    expected_epoch=expected_epoch,
                                    expected_process_id=expected_process_id, is_zero_only=is_zero_only)
    first_index = None
    first_status = None
    for index, (receipt, raw) in enumerate(watchdog_rows):
        status = history.accept(receipt, raw, allow_timeout=False)
        if status is not None and first_index is None:
            first_index, first_status = index, status
    if first_index is None:
        raise ValueError("missing observed first post-arm leased episode feedback")
    arm_wall_s = history.arm_ns / 1e9
    require_preparation_contacts_clear(contact_rows, arm_wall_s=arm_wall_s)
    contact_index = next((index for index, row in enumerate(contact_rows)
                          if _timestamp_ns(row[0], "episode contact receipt") >= history.arm_ns),
                         len(contact_rows))
    return EpisodeFeedbackStart(first_index, contact_index, first_status, arm_wall_s)


def consume_episode_rows(rows: Sequence, cursor: int) -> tuple[int, tuple]:
    """Advance by the captured batch size; a concurrent append stays pending."""
    if type(cursor) is not int or not 0 <= cursor <= len(rows):
        raise ValueError("episode cursor must identify retained history")
    batch = tuple(rows[cursor:])
    return cursor + len(batch), batch


def episode_current_feedback_failures(failures: Sequence[str], *,
                                     is_zero_only: bool) -> list[str]:
    """Share the live predicate without relaxing zero-only requirements."""
    return [failure for failure in failures
            if is_zero_only or failure != "wheel_target_nonzero"]


class EpisodeContactHistory:
    """Contact membership uses observed receipt order, never physical source time."""
    def __init__(self, arm_wall_s: float) -> None:
        self.arm_wall_s = arm_wall_s
        self.previous_receipt_ns = 0
        self.first_unexpected_receipt_ns: int | None = None

    def extend(self, rows: Sequence[tuple]) -> None:
        require_preparation_contacts_clear(rows, arm_wall_s=self.arm_wall_s)
        for row in rows:
            receipt_ns = _timestamp_ns(row[0], "episode contact receipt")
            if receipt_ns < self.previous_receipt_ns:
                raise ValueError("episode contact receipt time rewound")
            self.previous_receipt_ns = receipt_ns
            if row[-1] and self.first_unexpected_receipt_ns is None:
                self.first_unexpected_receipt_ns = receipt_ns

    def collision_at(self, pose_receipt_wall_s: float) -> bool:
        return (self.first_unexpected_receipt_ns is not None
                and self.first_unexpected_receipt_ns <= _timestamp_ns(
                    pose_receipt_wall_s, "pose receipt"))

    def require_terminal_reconciled(self, terminal_receipt_wall_s: float, outcome: str) -> None:
        if outcome != "collision" and self.collision_at(terminal_receipt_wall_s):
            raise ValueError("observed preterminal contact conflicts with terminal outcome")


@dataclass(frozen=True)
class EpisodeVelocityEvidence:
    row_index: int
    receipt_wall_s: float
    simulation_time_s: float
    linear_mps: float
    angular_radps: float
    offset_sim_s: float
    interval_is_stopped: bool
    interval_sample_count: int
    coverage_sim_s: float


class EpisodeVelocityHistory:
    """Causal velocity plus closed, observed coverage of each pose interval.

    A sample at/after a pose stamp closes the observed odometry prefix. Its
    velocity is never borrowed backwards. Rewinds/conflicting duplicates reject
    the history; this watermark does not claim complete transport delivery.
    """
    def __init__(self, *, start_sim_s: float, arm_wall_s: float,
                 stopped_linear_mps: float = 0.003, stopped_angular_radps: float = 0.005) -> None:
        self.start_ns = _timestamp_ns(start_sim_s, "episode start")
        self.arm_ns = _timestamp_ns(arm_wall_s, "native arm")
        self.stopped_linear_mps = stopped_linear_mps
        self.stopped_angular_radps = stopped_angular_radps
        self.rows: list[tuple[int, tuple]] = []
        self.stamps: list[int] = []
        self.previous_receipt_ns = 0

    def extend(self, rows: Sequence[tuple], *, first_row_index: int,
               snapshot_wall_s: float | None = None) -> None:
        for index, row in enumerate(rows, first_row_index):
            if len(row) != 7 or not all(type(v) in (int, float) and math.isfinite(v) for v in row):
                raise ValueError("episode odometry must contain finite receipt, stamp, pose and velocity")
            receipt_ns = _timestamp_ns(row[0], "odometry receipt")
            stamp_ns = _timestamp_ns(row[1], "odometry simulation stamp")
            if receipt_ns <= 0:
                raise ValueError("odometry receipt must be positive")
            if snapshot_wall_s is not None and receipt_ns > _timestamp_ns(snapshot_wall_s, "metric snapshot"):
                raise ValueError("odometry receipt is after its metric snapshot")
            if stamp_ns < self.start_ns - 300_000_000:
                if receipt_ns >= self.arm_ns:
                    raise ValueError("post-arm odometry source precedes episode coverage")
                continue
            if receipt_ns < self.previous_receipt_ns or (self.stamps and stamp_ns < self.stamps[-1]):
                raise ValueError("episode odometry source or receipt time rewound")
            if self.stamps and stamp_ns == self.stamps[-1]:
                if row[2:] != self.rows[-1][1][2:]:
                    raise ValueError("conflicting odometry at equal simulation stamp")
                self.previous_receipt_ns = receipt_ns
                continue
            self.rows.append((index, tuple(row)))
            self.stamps.append(stamp_ns)
            self.previous_receipt_ns = receipt_ns

    def select(self, *, sim_time_s: float, previous_sim_s: float,
               pose_receipt_wall_s: float, snapshot_wall_s: float) -> EpisodeVelocityEvidence | None:
        current_ns = _timestamp_ns(sim_time_s, "pose simulation stamp")
        previous_ns = _timestamp_ns(previous_sim_s, "previous pose simulation stamp")
        receipt_ns = _timestamp_ns(pose_receipt_wall_s, "pose receipt")
        now_ns = _timestamp_ns(snapshot_wall_s, "snapshot receipt")
        if now_ns < receipt_ns:
            raise ValueError("pose receipt is after its metric snapshot")
        if not self.stamps or self.stamps[-1] < current_ns:
            if now_ns - receipt_ns > 300_000_000:
                raise ValueError("odometry coverage missing beyond 300 ms original-receipt wait")
            return None
        selected = bisect_right(self.stamps, current_ns) - 1
        begin = bisect_right(self.stamps, previous_ns) - 1
        if selected < 0 or begin < 0:
            raise ValueError("missing causal odometry at episode interval boundary")
        end = bisect_right(self.stamps, current_ns - 1)  # First stamp >= pose, for coverage only.
        coverage = self.stamps[end]
        interval = self.rows[begin:selected + 1]
        coverage_stamps = self.stamps[begin:end + 1]
        if (current_ns - self.stamps[selected] > 300_000_000
                or any(b - a > 300_000_000 for a, b in zip(coverage_stamps, coverage_stamps[1:]))):
            raise ValueError("episode odometry observed sample gap exceeds 300 ms")
        row_index, row = self.rows[selected]
        if abs(_timestamp_ns(row[0], "odometry receipt") - receipt_ns) > 300_000_000:
            raise ValueError("causal odometry receipt differs from pose receipt by more than 300 ms")
        if any(_timestamp_ns(r[0], "odometry receipt") > now_ns for _, r in self.rows[begin:end + 1]):
            raise ValueError("odometry receipt is after its metric snapshot")
        stopped = all(abs(r[5]) <= self.stopped_linear_mps
                      and abs(r[6]) <= self.stopped_angular_radps for _, r in interval)
        return EpisodeVelocityEvidence(row_index, row[0], row[1], row[5], row[6],
                                       (self.stamps[selected] - current_ns) / 1e9,
                                       stopped, len(interval), coverage / 1e9)


@dataclass(frozen=True)
class EpisodeTerminalTiming:
    arm_wall_s: float
    observation_wall_s: float
    accepted_wall_s: float
    source_wall_s: float

    def __post_init__(self) -> None:
        arm = _timestamp_ns(self.arm_wall_s, "native arm")
        receipt = _timestamp_ns(self.observation_wall_s, "terminal receipt")
        accepted = _timestamp_ns(self.accepted_wall_s, "terminal acceptance")
        source = _timestamp_ns(self.source_wall_s, "terminal source")
        if not arm <= receipt <= accepted or not -2_000 <= receipt - source <= 300_000_000:
            raise ValueError("terminal metric times must retain their original monotonic provenance")

    @property
    def wall_elapsed_s(self) -> float:
        return (_timestamp_ns(self.observation_wall_s, "terminal receipt")
                - _timestamp_ns(self.arm_wall_s, "native arm")) / 1e9


@dataclass(frozen=True)
class EpisodeUpdate:
    outcome: str | None
    elapsed_sim_s: float
    goal_distance_m: float
    stopped_hold_sim_s: float
    path_length_m: float


class PointGoalEpisodeMonitor:
    """Evaluate one-frame poses with separately validated observed velocity history."""
    def __init__(self, *, start_sim_s: float, start_x_m: float, start_y_m: float,
                 goal_x_m: float, goal_y_m: float, coordinate_frame: str,
                 timeout_sim_s: float = 120.0,
                 goal_tolerance_m: float = 0.25, goal_hold_sim_s: float = 1.0,
                 stopped_linear_mps: float = 0.003, stopped_angular_radps: float = 0.005,
                 max_sample_gap_sim_s: float = 0.300) -> None:
        values = (start_sim_s, start_x_m, start_y_m, goal_x_m, goal_y_m, timeout_sim_s,
                  goal_tolerance_m, goal_hold_sim_s, stopped_linear_mps,
                  stopped_angular_radps, max_sample_gap_sim_s)
        if not all(math.isfinite(value) for value in values):
            raise ValueError("episode parameters must be finite")
        if not isinstance(coordinate_frame, str) or not coordinate_frame.strip():
            raise ValueError("episode coordinate frame must be a non-empty string")
        if (timeout_sim_s <= 0.0 or goal_tolerance_m <= 0.0 or goal_hold_sim_s <= 0.0
                or stopped_linear_mps < 0.0 or stopped_angular_radps < 0.0
                or max_sample_gap_sim_s <= 0.0):
            raise ValueError("episode limits must be positive (velocity thresholds may be zero)")
        self.start_sim_s = start_sim_s
        self.coordinate_frame = coordinate_frame.strip()
        self.goal_x_m, self.goal_y_m = goal_x_m, goal_y_m
        self.timeout_sim_s, self.goal_tolerance_m = timeout_sim_s, goal_tolerance_m
        self.goal_hold_sim_s = goal_hold_sim_s
        self.stopped_linear_mps, self.stopped_angular_radps = stopped_linear_mps, stopped_angular_radps
        self.max_sample_gap_sim_s = max_sample_gap_sim_s
        self.previous_sim_s = start_sim_s
        self.previous_x_m, self.previous_y_m = start_x_m, start_y_m
        self.previous_velocity: tuple[float, float] | None = None
        self.path_length_m = 0.0
        self.goal_entry_sim_s: float | None = None
        self.goal_hold_sim_s_observed = 0.0
        self.outcome: str | None = None
        self.terminal_update: EpisodeUpdate | None = None
        self.final_goal_distance_m = math.hypot(goal_x_m - start_x_m, goal_y_m - start_y_m)

    def observe(self, *, sim_time_s: float, x_m: float, y_m: float, linear_mps: float,
                angular_radps: float, frame_id: str, collision: bool = False,
                stopped_interval_is_valid: bool = True) -> EpisodeUpdate:
        values = (sim_time_s, x_m, y_m, linear_mps, angular_radps)
        if not all(math.isfinite(value) for value in values):
            raise ValueError("episode sample must contain finite synchronized values")
        if frame_id != self.coordinate_frame:
            raise ValueError(f"episode sample frame '{frame_id}' does not match coordinate frame '{self.coordinate_frame}'")
        sim_ns = round(sim_time_s * 1_000_000_000)
        previous_ns = round(self.previous_sim_s * 1_000_000_000)
        if sim_ns < previous_ns:
            raise ValueError("simulation time rewound inside an episode")
        if self.terminal_update is not None:
            return self.terminal_update
        if (sim_ns == previous_ns and self.previous_velocity is not None
                and ((x_m, y_m) != (self.previous_x_m, self.previous_y_m)
                     or (linear_mps, angular_radps) != self.previous_velocity)):
            raise ValueError("conflicting episode sample at equal simulation stamp")
        gap_ns = sim_ns - previous_ns
        self.path_length_m += math.hypot(x_m - self.previous_x_m, y_m - self.previous_y_m)
        self.previous_sim_s, self.previous_x_m, self.previous_y_m = sim_time_s, x_m, y_m
        self.previous_velocity = (linear_mps, angular_radps)
        self.final_goal_distance_m = math.hypot(self.goal_x_m - x_m, self.goal_y_m - y_m)
        if collision:
            self.outcome = "collision"
            self.goal_hold_sim_s_observed = 0.0
        elif sim_ns >= round(self.start_sim_s * 1e9) + round(self.timeout_sim_s * 1e9):
            self.outcome = "timeout"
            self.goal_hold_sim_s_observed = 0.0
        else:
            within_goal = self.final_goal_distance_m <= self.goal_tolerance_m
            stopped = (abs(linear_mps) <= self.stopped_linear_mps
                       and abs(angular_radps) <= self.stopped_angular_radps)
            if within_goal and stopped:
                if (self.goal_entry_sim_s is None or not stopped_interval_is_valid
                        or gap_ns > round(self.max_sample_gap_sim_s * 1e9)):
                    self.goal_entry_sim_s = sim_time_s
                    self.goal_hold_sim_s_observed = 0.0
                else:
                    self.goal_hold_sim_s_observed = (sim_ns - round(self.goal_entry_sim_s * 1e9)) / 1e9
                if round(self.goal_hold_sim_s_observed * 1e9) >= round(self.goal_hold_sim_s * 1e9):
                    self.outcome = "success"
            else:
                self.goal_entry_sim_s = None
                self.goal_hold_sim_s_observed = 0.0
        update = self._update(sim_time_s)
        if self.outcome is not None:
            self.terminal_update = update
        return update

    def _update(self, sim_time_s: float) -> EpisodeUpdate:
        return EpisodeUpdate(self.outcome, max(0, round(sim_time_s * 1e9)
            - round(self.start_sim_s * 1e9)) / 1e9,
            self.final_goal_distance_m, self.goal_hold_sim_s_observed, self.path_length_m)

@dataclass(frozen=True)
class EpisodeObservation:
    receipt_wall_s: float
    status: WatchdogStatus
    x_m: float
    y_m: float
    yaw_rad: float
    velocity: EpisodeVelocityEvidence
    update: EpisodeUpdate

    def csv_row(self) -> tuple:
        return (self.receipt_wall_s, self.status.simulation_time_s, self.x_m, self.y_m,
                self.yaw_rad, self.velocity.linear_mps, self.velocity.angular_radps,
                self.update.goal_distance_m, self.update.stopped_hold_sim_s,
                self.update.path_length_m, self.update.outcome or "running",
                self.velocity.row_index, self.velocity.receipt_wall_s,
                self.velocity.simulation_time_s, self.velocity.offset_sim_s,
                self.velocity.interval_is_stopped, self.velocity.interval_sample_count,
                self.velocity.coverage_sim_s)


EPISODE_TRAJECTORY_COLUMNS = (
    "receipt_monotonic_s", "simulation_time_s", "gt_x_m", "gt_y_m", "gt_yaw_rad",
    "odom_linear_mps", "odom_angular_radps", "goal_distance_m", "goal_hold_sim_s",
    "path_length_m", "outcome", "odom_row_index", "odom_receipt_monotonic_s",
    "odom_simulation_time_s", "odom_offset_sim_s", "odom_interval_is_stopped",
    "odom_interval_sample_count", "odom_coverage_sim_time_s",
)


def observe_episode_feedback(*, monitor: PointGoalEpisodeMonitor,
                             feedback: EpisodeFeedbackHistory,
                             velocities: EpisodeVelocityHistory,
                             contacts: EpisodeContactHistory, receipt_wall_s: float,
                             raw: str, snapshot_wall_s: float) -> EpisodeObservation | None:
    """Consume one metric row only when its causal observed coverage is ready."""
    status = feedback.validate(receipt_wall_s, raw)
    if status is None:
        raise ValueError("pre-arm feedback cannot enter the active metric stream")
    fields = {key: value for token in raw.split()[1:] if "=" in token
              for key, value in (token.split("=", 1),)}
    try:
        x_m, y_m, yaw_rad = (float(fields[name]) for name in ("x", "y", "yaw"))
    except (KeyError, ValueError) as exc:
        raise ValueError("watchdog state lacks Gazebo ground-truth pose") from exc
    if not all(math.isfinite(value) for value in (x_m, y_m, yaw_rad)):
        raise ValueError("watchdog ground-truth pose must be finite")
    velocity = velocities.select(sim_time_s=status.simulation_time_s,
        previous_sim_s=monitor.previous_sim_s, pose_receipt_wall_s=receipt_wall_s,
        snapshot_wall_s=snapshot_wall_s)
    if velocity is None:
        return None
    if feedback.accept(receipt_wall_s, raw) is None:
        raise ValueError("pre-arm feedback cannot enter the active metric stream")
    update = monitor.observe(sim_time_s=status.simulation_time_s, x_m=x_m, y_m=y_m,
        linear_mps=velocity.linear_mps, angular_radps=velocity.angular_radps,
        frame_id=monitor.coordinate_frame, collision=contacts.collision_at(receipt_wall_s),
        stopped_interval_is_valid=velocity.interval_is_stopped)
    # Native timeout validity is independent of collision-first outcome precedence.
    if update.outcome == "timeout" and status.state != "episode_timeout":
        raise ValueError("episode monitor reached timeout without downstream timeout latch")
    return EpisodeObservation(receipt_wall_s, status, x_m, y_m, yaw_rad, velocity, update)


def benchmark_arm_sim_time_s_from_event(
    event: Mapping[str, object],
    *,
    expected_boot_id: str,
    expected_epoch: int,
    expected_process_id: int,
) -> float:
    """Read the exact simulation-time origin from the watchdog's explicit arm trace."""
    if (
        event.get("event") != "armed"
        or event.get("state") != "armed"
        or event.get("clock") != "CLOCK_MONOTONIC"
        or event.get("boot_id") != expected_boot_id
        or event.get("epoch") != expected_epoch
        or event.get("pid") != expected_process_id
    ):
        raise ValueError("watchdog arm event identity does not match this episode")
    sim_ns = event.get("sim_ns")
    monotonic_ns = event.get("monotonic_ns")
    if (
        isinstance(sim_ns, bool) or not isinstance(sim_ns, int) or sim_ns < 0
        or isinstance(monotonic_ns, bool) or not isinstance(monotonic_ns, int)
        or monotonic_ns <= 0
    ):
        raise ValueError("watchdog arm event has invalid timestamps")
    return sim_ns / 1_000_000_000.0


def benchmark_command_cutoff_sim_ns(
    arm_event: Mapping[str, object], *, expected_boot_id: str,
    expected_epoch: int, expected_process_id: int,
    timeout_sim_ns: int = 120_000_000_000,
    goal_hold_sim_ns: int = 1_000_000_000,
) -> int:
    """Latest command-window cutoff; hard timeout and goal dwell stay unchanged."""
    benchmark_arm_sim_time_s_from_event(
        arm_event, expected_boot_id=expected_boot_id, expected_epoch=expected_epoch,
        expected_process_id=expected_process_id)
    if (type(timeout_sim_ns) is not int or type(goal_hold_sim_ns) is not int
            or not 0 < goal_hold_sim_ns < timeout_sim_ns):
        raise ValueError("invalid terminal command-window durations")
    return arm_event["sim_ns"] + timeout_sim_ns - goal_hold_sim_ns


def benchmark_timeout_wall_s_from_event(
    event: Mapping[str, object],
    *,
    expected_boot_id: str,
    expected_epoch: int,
    expected_process_id: int,
    episode_start_sim_s: float,
    timeout_sim_s: float,
) -> float:
    """Return the monotonic trigger time for a validated downstream episode timeout."""
    if (
        event.get("event") != "episode_timeout"
        or event.get("state") != "episode_timeout"
        or event.get("clock") != "CLOCK_MONOTONIC"
        or event.get("boot_id") != expected_boot_id
        or event.get("epoch") != expected_epoch
        or event.get("pid") != expected_process_id
        or not math.isfinite(episode_start_sim_s)
        or not math.isfinite(timeout_sim_s)
        or timeout_sim_s <= 0.0
    ):
        raise ValueError("watchdog episode-timeout event identity is invalid")
    sim_ns = event.get("sim_ns")
    monotonic_ns = event.get("monotonic_ns")
    if (
        isinstance(sim_ns, bool) or not isinstance(sim_ns, int) or sim_ns < 0
        or isinstance(monotonic_ns, bool) or not isinstance(monotonic_ns, int)
        or monotonic_ns <= 0
        or sim_ns < round(episode_start_sim_s * 1_000_000_000) + round(timeout_sim_s * 1_000_000_000)
    ):
        raise ValueError("watchdog episode-timeout event is early or has invalid timestamps")
    return monotonic_ns / 1_000_000_000.0


def watchdog_episode_timeout_is_valid(
    status: WatchdogStatus | None,
    *,
    now_wall_s: float | None = None,
    expected_boot_id: str,
    expected_epoch: int,
    expected_process_id: int,
    episode_start_sim_s: float,
    timeout_sim_s: float,
    max_status_age_s: float = 0.300,
) -> bool:
    """Accept only a fresh, same-epoch, zero-target timeout after the full episode.

    Live callers omit now_wall_s so the clock is sampled after the status
    argument. A loop timestamp taken before a blocking publish can predate a
    newly received status and incorrectly classify it as coming from the future.
    Recorded-data callers may supply an explicit evaluation timestamp.
    """
    if now_wall_s is None:
        now_wall_s = time.monotonic()
    if status is None or not all(math.isfinite(value) for value in (
        now_wall_s, episode_start_sim_s, timeout_sim_s, max_status_age_s,
        status.simulation_time_s, status.source_wall_s,
    )):
        return False
    if (
        timeout_sim_s <= 0.0 or max_status_age_s <= 0.0
        or status.state != "episode_timeout"
        or not status.wheel_targets_zero
        or status.boot_id != expected_boot_id
        or status.epoch != expected_epoch
        or status.process_id != expected_process_id
        or status.source_wall_s <= 0.0
        or not -0.000002 <= now_wall_s - status.source_wall_s <= max_status_age_s
        # Compare ROS simulation deadlines at nanosecond resolution. Adding
        # float seconds first can reject an exact native watchdog deadline.
        or round(status.simulation_time_s * 1_000_000_000)
           < round(episode_start_sim_s * 1_000_000_000) + round(timeout_sim_s * 1_000_000_000)
    ):
        return False
    return True


def _contact_model_name(collision: str) -> str:
    name = collision.strip().lower().lstrip("/")
    if name.startswith("world/"):
        parts = name.split("/")
        if len(parts) >= 6 and parts[2] == "model" and parts[4] == "link":
            return parts[3]
    elif name.startswith("model/"):
        parts = name.split("/")
        if len(parts) >= 4 and parts[2] == "link":
            return parts[1]
    return name.split("::", 1)[0].split("/", 1)[0]


def unexpected_robot_contact(collision_a: str, collision_b: str) -> bool:
    """True for robot contact with non-ground geometry."""
    a = _contact_model_name(collision_a)
    b = _contact_model_name(collision_b)
    if (a == "robot_aplus") == (b == "robot_aplus"):
        return False
    other = b if a == "robot_aplus" else a
    return other not in {"floor", "ground", "ground_plane"}


def count_nonzero_candidate_rows(rows) -> int:
    """Count nonzero TwistStamped candidates in observer tuple layout.

    Observer rows are (receipt wall, source monotonic seconds, linear x,
    angular z, source monotonic nanoseconds). Keeping the column selection in
    one tested helper avoids classifying a timestamp as a velocity.
    """
    count = 0
    for row in rows:
        if len(row) < 4:
            raise ValueError("candidate row must include linear and angular velocity fields")
        linear_mps = float(row[2])
        angular_radps = float(row[3])
        if not (math.isfinite(linear_mps) and math.isfinite(angular_radps)):
            raise ValueError("candidate velocity fields must be finite")
        count += int(linear_mps != 0.0 or angular_radps != 0.0)
    return count
