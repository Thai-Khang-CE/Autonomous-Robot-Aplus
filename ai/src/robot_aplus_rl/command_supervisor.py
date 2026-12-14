"""Independent command gate. No ROS callbacks or policy inference run here."""

from dataclasses import dataclass
from enum import StrEnum
import math

from robot_aplus_rl.config import EnvConfig
from robot_aplus_rl.offline_control import ControlLimits, OfflineInputs, Velocity
from robot_aplus_rl.scan_observation import ScanMount, ScanPreprocessor

POLICY_TOPIC = "/cmd_vel_policy"
FINAL_TOPIC = "/cmd_vel"
COMMAND_FRAME = "base_link"


@dataclass(frozen=True)
class PolicyCommand:
    velocity: Velocity
    created_at: float  # Host monotonic timestamp taken before inference.


@dataclass(frozen=True)
class SafetyFeedback:
    inputs: OfflineInputs | None
    sim_time: float | None
    clock_advanced_at: float | None
    has_tf: bool
    has_clock_rewound: bool = False
    clock_epoch: int = 0
    clock_publisher_count: int | None = None
    epoch_started_at: float = 0.0
    ros_clock_publisher_count: int | None = None
    gazebo_clock_publisher_count: int | None = None
    is_localization_required: bool = False
    has_valid_localization: bool = True
    localization_reason: str | None = None
    sim_time_ns: int | None = None


class StopReason(StrEnum):
    FORWARDED = "forwarded"
    DISARMED = "disarmed"
    EMERGENCY_STOP = "emergency_stop"
    ROUTING_CONFLICT = "routing_conflict"
    DOWNSTREAM_STOP = "downstream_stop"
    CLOCK_FAULT = "clock_fault"
    TIMER_OVERRUN = "timer_overrun"
    MISSING_TF = "missing_tf"
    LOCALIZATION_FAULT = "localization_fault"
    MISSING_FEEDBACK = "missing_feedback"
    STALE_FEEDBACK = "stale_feedback"
    INVALID_OBSERVATION = "invalid_observation"
    CLEARANCE_GUARD = "clearance_guard"
    GOAL_REACHED = "goal_reached"
    MISSING_COMMAND = "missing_command"
    STALE_COMMAND = "stale_command"
    INVALID_COMMAND = "invalid_command"


@dataclass(frozen=True)
class SafetyDecision:
    reason: StopReason
    velocity: Velocity = Velocity()


def _is_fresh(now: float, stamp: float, max_age: float) -> bool:
    return math.isfinite(stamp) and stamp >= 0.0 and -1e-9 <= now - stamp <= max_age + 1e-9


def _slew(previous: float, target: float, maximum_change: float) -> float:
    return min(previous + maximum_change, max(previous - maximum_change, target))


class CommandSafetySupervisor:
    """A supervisor instance is owned by a separate wall-clock process."""

    def __init__(
        self, config: EnvConfig, limits: ControlLimits = ControlLimits(), mount: ScanMount = ScanMount(),
        goal_approach_tolerance_m: float | None = None,
    ) -> None:
        goal_approach_tolerance = (
            config.goal_tolerance if goal_approach_tolerance_m is None
            else goal_approach_tolerance_m
        )
        if (type(goal_approach_tolerance) not in (int, float)
                or not math.isfinite(goal_approach_tolerance)
                or not 0.0 < goal_approach_tolerance <= config.goal_tolerance):
            raise ValueError("goal approach tolerance must be positive and no larger than the task tolerance")
        self._scan = ScanPreprocessor(config, mount)
        self._limits = limits
        self._base_clearance = max(config.robot_radius, limits.minimum_clearance)
        self._goal_tolerance = float(goal_approach_tolerance)
        self._armed_at: float | None = None
        self._is_emergency_stopped = False
        self._previous = Velocity()
        self._last_tick: float | None = None
        self._last_sim_time: float | None = None
        self._armed_clock_epoch: int | None = None
        self._last_sensor_times: tuple[float, float] | None = None
        self._last_command_at: float | None = None
        self._requires_new_command_after: float | None = None

    @property
    def has_arm_authorization(self) -> bool:
        return self._armed_at is not None and not self._is_emergency_stopped

    def can_arm(self, now: float, feedback: SafetyFeedback | None = None) -> bool:
        if (
            self._is_emergency_stopped or self._armed_at is not None
            or not math.isfinite(now) or now < 0.0
        ):
            return False
        if feedback is not None:
            if (
                feedback.has_clock_rewound
                or (feedback.clock_publisher_count is not None
                    and feedback.clock_publisher_count != 1)
                or feedback.sim_time is None
                or not math.isfinite(feedback.sim_time) or feedback.sim_time < 0.0
                or feedback.clock_advanced_at is None
                or not _is_fresh(now, feedback.clock_advanced_at, self._limits.max_sample_age)
            ):
                return False
            if self._feedback_fault(now, feedback, track_sensor_times=False) is not None:
                return False
        return True

    def can_schedule_terminal_stop(self, now: float, feedback: SafetyFeedback) -> bool:
        """Read-only validation for reducing an active session's command window."""
        return bool(
            self.has_arm_authorization and math.isfinite(now)
            and not feedback.has_clock_rewound
            and feedback.clock_epoch == self._armed_clock_epoch
            and feedback.clock_publisher_count == 1
            and feedback.sim_time is not None and math.isfinite(feedback.sim_time)
            and feedback.sim_time >= 0.0
            and (self._last_sim_time is None or feedback.sim_time >= self._last_sim_time)
            and feedback.clock_advanced_at is not None
            and _is_fresh(now, feedback.clock_advanced_at, self._limits.max_sample_age)
            and self._feedback_fault(now, feedback, track_sensor_times=False) is None
        )

    def arm(self, now: float, feedback: SafetyFeedback | None = None) -> bool:
        if not self.can_arm(now, feedback):
            return False
        self._last_sensor_times = None
        self._last_sim_time = feedback.sim_time if feedback is not None else None
        self._armed_clock_epoch = feedback.clock_epoch if feedback is not None else None
        self._armed_at = now
        self._last_tick = now
        self._last_command_at = None
        self._requires_new_command_after = now
        self._previous = Velocity()
        return True

    def downstream_stop(self) -> SafetyDecision:
        return self._disarm(StopReason.DOWNSTREAM_STOP)

    def emergency_stop(self) -> SafetyDecision:
        self._is_emergency_stopped = True
        return self._stop(StopReason.EMERGENCY_STOP)

    def tick(
        self, now: float, command: PolicyCommand | None, feedback: SafetyFeedback,
        *, has_exclusive_route: bool,
    ) -> SafetyDecision:
        if self._is_emergency_stopped:
            return self._stop(StopReason.EMERGENCY_STOP)
        if self._armed_at is None:
            return self._stop(StopReason.DISARMED)
        if not has_exclusive_route:
            return self._disarm(StopReason.ROUTING_CONFLICT)
        assert self._last_tick is not None
        if not math.isfinite(now) or now < self._last_tick:
            return self._disarm(StopReason.CLOCK_FAULT)
        dt = now - self._last_tick
        self._last_tick = now
        if dt > self._limits.max_tick_gap:
            return self._disarm(StopReason.TIMER_OVERRUN)
        if (
            feedback.has_clock_rewound
            or (feedback.clock_publisher_count is not None
                and feedback.clock_publisher_count != 1)
            or (self._armed_clock_epoch is not None
                and feedback.clock_epoch != self._armed_clock_epoch)
            or feedback.sim_time is None
            or not math.isfinite(feedback.sim_time) or feedback.sim_time < 0
            or (self._last_sim_time is not None and feedback.sim_time < self._last_sim_time)
        ):
            return self._disarm(StopReason.CLOCK_FAULT)
        self._last_sim_time = feedback.sim_time
        if feedback.clock_advanced_at is None or not _is_fresh(
            now, feedback.clock_advanced_at, self._limits.max_sample_age
        ):
            return self._disarm(StopReason.CLOCK_FAULT)

        reason = self._feedback_fault(now, feedback)
        if reason is not None:
            if reason == StopReason.LOCALIZATION_FAULT:
                return self._disarm(reason)
            return self._stop(reason)
        if command is None:
            return self._stop(StopReason.MISSING_COMMAND)
        if (
            not _is_fresh(now, command.created_at, self._limits.max_sample_age)
            or (
                self._requires_new_command_after is not None
                and command.created_at < self._requires_new_command_after
            )
            or (self._last_command_at is not None and command.created_at < self._last_command_at)
        ):
            return self._stop(StopReason.STALE_COMMAND)
        self._last_command_at = command.created_at
        velocity = command.velocity
        if not (
            0.0 <= velocity.linear <= self._limits.max_linear_velocity
            and abs(velocity.angular) <= self._limits.max_angular_velocity
        ):
            return self._stop(StopReason.INVALID_COMMAND)
        if velocity == Velocity():
            return self._stop(StopReason.FORWARDED)
        self._previous = Velocity(
            _slew(self._previous.linear, velocity.linear, self._limits.max_linear_acceleration * dt),
            _slew(self._previous.angular, velocity.angular, self._limits.max_angular_acceleration * dt),
        )
        return SafetyDecision(StopReason.FORWARDED, self._previous)

    def _feedback_fault(self, now: float, feedback: SafetyFeedback, *,
                        track_sensor_times: bool = True) -> StopReason | None:
        inputs = feedback.inputs
        if feedback.is_localization_required and not feedback.has_valid_localization:
            return StopReason.LOCALIZATION_FAULT
        if not feedback.has_tf:
            return StopReason.MISSING_TF
        if inputs is None:
            return StopReason.MISSING_FEEDBACK
        assert feedback.sim_time is not None
        max_age = self._limits.max_sample_age
        if any(
            not _is_fresh(now, stamp.received_at, max_age)
            or not _is_fresh(feedback.sim_time, stamp.sim_time, max_age)
            for stamp in (inputs.scan_stamp, inputs.pose_stamp)
        ) or abs(inputs.scan_stamp.sim_time - inputs.pose_stamp.sim_time) > self._limits.max_sensor_skew + 1e-9:
            return StopReason.STALE_FEEDBACK
        if self._armed_at is not None and (
            inputs.scan_stamp.received_at <= self._armed_at
            or inputs.pose_stamp.received_at <= self._armed_at
        ):
            return StopReason.STALE_FEEDBACK
        sensor_times = inputs.scan_stamp.sim_time, inputs.pose_stamp.sim_time
        if track_sensor_times and self._last_sensor_times is not None and any(
            current < previous
            for current, previous in zip(sensor_times, self._last_sensor_times, strict=True)
        ):
            return StopReason.STALE_FEEDBACK
        if track_sensor_times:
            self._last_sensor_times = sensor_times
        try:
            sample = self._scan.build(inputs.scan, inputs.pose, inputs.goal)
        except (TypeError, ValueError, OverflowError):
            return StopReason.INVALID_OBSERVATION
        speed = self._previous.linear
        clearance = self._base_clearance + speed * max_age + speed**2 / (
            2.0 * self._limits.max_linear_acceleration
        )
        if sample.minimum_range <= clearance:
            return StopReason.CLEARANCE_GUARD
        if sample.goal_distance <= self._goal_tolerance:
            return StopReason.GOAL_REACHED
        return None

    def _disarm(self, reason: StopReason) -> SafetyDecision:
        self._armed_at = None
        self._armed_clock_epoch = None
        return self._stop(reason)

    def _stop(self, reason: StopReason) -> SafetyDecision:
        was_moving = self._previous != Velocity()
        self._previous = Velocity()
        # Waiting for a new command must not move the recovery boundary on every
        # 20 Hz tick: inference runs at 5 Hz and may finish after several ticks.
        # Arm and actual feedback/validation faults still invalidate older work.
        if (self._armed_at is not None and reason is not StopReason.FORWARDED
                and (was_moving or reason not in (
                    StopReason.MISSING_COMMAND, StopReason.STALE_COMMAND,
                ))):
            self._requires_new_command_after = self._last_tick
        return SafetyDecision(reason)
