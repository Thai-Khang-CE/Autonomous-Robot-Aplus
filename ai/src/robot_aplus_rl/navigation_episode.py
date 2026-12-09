"""Deterministic Stage C point-goal episode rules."""
from __future__ import annotations
from collections.abc import Mapping
from dataclasses import dataclass
import math

from robot_aplus_rl.navigation_readiness import WatchdogStatus

@dataclass(frozen=True)
class EpisodeUpdate:
    outcome: str | None
    elapsed_sim_s: float
    goal_distance_m: float
    stopped_hold_sim_s: float
    path_length_m: float

class PointGoalEpisodeMonitor:
    """Evaluate an episode with start, goal, and observed pose in one frame."""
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
        self.path_length_m = 0.0
        self.goal_entry_sim_s: float | None = None
        self.goal_hold_sim_s_observed = 0.0
        self.outcome: str | None = None
        self.final_goal_distance_m = math.hypot(goal_x_m - start_x_m, goal_y_m - start_y_m)

    def observe(self, *, sim_time_s: float, x_m: float, y_m: float, linear_mps: float,
                angular_radps: float, frame_id: str, collision: bool = False) -> EpisodeUpdate:
        values = (sim_time_s, x_m, y_m, linear_mps, angular_radps)
        if not all(math.isfinite(value) for value in values):
            raise ValueError("episode sample must contain finite synchronized values")
        if frame_id != self.coordinate_frame:
            raise ValueError(
                f"episode sample frame '{frame_id}' does not match coordinate frame "
                f"'{self.coordinate_frame}'"
            )
        # ROS simulation stamps have nanosecond resolution. Compare durations
        # in that domain, including the episode monitor and its watchdog peer.
        sim_ns = round(sim_time_s * 1_000_000_000)
        previous_ns = round(self.previous_sim_s * 1_000_000_000)
        if sim_ns < previous_ns:
            raise ValueError("simulation time rewound inside an episode")
        if self.outcome is not None:
            return self._update(sim_time_s)
        gap_ns = sim_ns - previous_ns
        self.path_length_m += math.hypot(x_m - self.previous_x_m, y_m - self.previous_y_m)
        self.previous_sim_s, self.previous_x_m, self.previous_y_m = sim_time_s, x_m, y_m
        self.final_goal_distance_m = math.hypot(self.goal_x_m - x_m, self.goal_y_m - y_m)
        if collision:
            self.outcome = "collision"
            self.goal_hold_sim_s_observed = 0.0
        elif sim_ns >= (round(self.start_sim_s * 1_000_000_000)
                        + round(self.timeout_sim_s * 1_000_000_000)):
            self.outcome = "timeout"
            self.goal_hold_sim_s_observed = 0.0
        else:
            within_goal = self.final_goal_distance_m <= self.goal_tolerance_m
            stopped = (abs(linear_mps) <= self.stopped_linear_mps
                       and abs(angular_radps) <= self.stopped_angular_radps)
            if within_goal and stopped:
                if self.goal_entry_sim_s is None or gap_ns > round(self.max_sample_gap_sim_s * 1_000_000_000):
                    self.goal_entry_sim_s = sim_time_s
                    self.goal_hold_sim_s_observed = 0.0
                else:
                    self.goal_hold_sim_s_observed = (
                        sim_ns - round(self.goal_entry_sim_s * 1_000_000_000)
                    ) / 1_000_000_000
                if (round(self.goal_hold_sim_s_observed * 1_000_000_000)
                        >= round(self.goal_hold_sim_s * 1_000_000_000)):
                    self.outcome = "success"
            else:
                self.goal_entry_sim_s = None
                self.goal_hold_sim_s_observed = 0.0
        return self._update(sim_time_s)

    def _update(self, sim_time_s: float) -> EpisodeUpdate:
        return EpisodeUpdate(self.outcome, max(0, round(sim_time_s * 1_000_000_000)
            - round(self.start_sim_s * 1_000_000_000)) / 1_000_000_000,
                             self.final_goal_distance_m, self.goal_hold_sim_s_observed,
                             self.path_length_m)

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
    now_wall_s: float,
    expected_boot_id: str,
    expected_epoch: int,
    expected_process_id: int,
    episode_start_sim_s: float,
    timeout_sim_s: float,
    max_status_age_s: float = 0.300,
) -> bool:
    """Accept only a fresh, same-epoch, zero-target timeout after the full episode."""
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


def unexpected_robot_contact(collision_a: str, collision_b: str) -> bool:
    """True for robot contact with non-ground geometry."""
    a, b = collision_a.strip().lower(), collision_b.strip().lower()
    robot_a = a.startswith("robot_aplus::") or a.startswith("/robot_aplus/")
    robot_b = b.startswith("robot_aplus::") or b.startswith("/robot_aplus/")
    if robot_a == robot_b:
        return False
    other = b if robot_a else a
    return not any(marker in other for marker in
                   ("ground", "floor::", "::floor", "/ground", "/floor"))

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
