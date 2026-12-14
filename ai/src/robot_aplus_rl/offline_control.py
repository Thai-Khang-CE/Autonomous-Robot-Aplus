"""Evaluate a policy tick without ROS, Gazebo or command publication."""

import math
from dataclasses import dataclass
from enum import StrEnum
from typing import Protocol

import numpy as np

from robot_aplus_rl.config import EnvConfig
from robot_aplus_rl.navigation_contract import decode_action
from robot_aplus_rl.scan_observation import (
    LaserScan,
    PlanarGoal,
    PlanarPose,
    ScanMount,
    ScanPreprocessor,
)


class Policy(Protocol):
    def predict(self, observation: np.ndarray) -> np.ndarray: ...


@dataclass(frozen=True)
class SensorStamp:
    sim_time: float
    received_at: float  # Same monotonic clock as the caller's tick.


@dataclass(frozen=True)
class OfflineInputs:
    scan: LaserScan
    scan_stamp: SensorStamp
    pose: PlanarPose
    pose_stamp: SensorStamp
    goal: PlanarGoal


@dataclass(frozen=True)
class Velocity:
    linear: float = 0.0
    angular: float = 0.0


@dataclass(frozen=True)
class ControlLimits:
    """Gazebo DiffDrive limits and provisional offline watchdog thresholds."""

    max_linear_velocity: float = 0.25
    max_angular_velocity: float = 0.7
    max_linear_acceleration: float = 0.12
    max_angular_acceleration: float = 0.6
    max_sample_age: float = 0.3
    max_sensor_skew: float = 0.15
    max_tick_gap: float = 0.3
    minimum_clearance: float = 0.25

    def __post_init__(self) -> None:
        values = (
            self.max_linear_velocity, self.max_angular_velocity,
            self.max_linear_acceleration, self.max_angular_acceleration,
            self.max_sample_age, self.max_sensor_skew, self.max_tick_gap, self.minimum_clearance,
        )
        if not all(math.isfinite(value) and value > 0 for value in values):
            raise ValueError("control limits must be positive and finite")


class DecisionReason(StrEnum):
    APPLIED = "applied"
    ARMING = "arming"
    NO_INPUT = "no_input"
    INVALID_CLOCK = "invalid_clock"
    CLOCK_REWOUND = "clock_rewound"
    CLOCK_STALLED = "clock_stalled"
    MISSED_TICK = "missed_tick"
    INVALID_STAMP = "invalid_stamp"
    STALE_INPUT = "stale_input"
    UNSYNCHRONIZED_INPUT = "unsynchronized_input"
    INVALID_OBSERVATION = "invalid_observation"
    GOAL_REACHED = "goal_reached"
    CLEARANCE_GUARD = "clearance_guard"
    POLICY_ERROR = "policy_error"
    INVALID_ACTION = "invalid_action"


@dataclass(frozen=True)
class ControlDecision:
    reason: DecisionReason
    velocity: Velocity = Velocity()
    policy_velocity: Velocity | None = None
    limited_target: Velocity | None = None


# Tolerate arithmetic roundoff at time thresholds, in seconds.
_TIME_EPSILON = 1e-9


class OfflinePolicyAdapter:
    """One instance per episode. A clock rewind requires a new instance and fresh inputs."""

    def __init__(
        self, policy: Policy, config: EnvConfig, limits: ControlLimits = ControlLimits(),
        mount: ScanMount = ScanMount(),
        goal_approach_tolerance_m: float | None = None,
    ) -> None:
        goal_approach_tolerance = (
            config.goal_tolerance if goal_approach_tolerance_m is None
            else goal_approach_tolerance_m
        )
        if not all(math.isfinite(value) for value in (
            config.dt, config.goal_tolerance, config.max_linear_velocity,
            config.max_angular_velocity, config.robot_radius,
        )):
            raise ValueError("policy timing and velocity settings must be finite")
        if (type(goal_approach_tolerance) not in (int, float)
                or not math.isfinite(goal_approach_tolerance)
                or not 0.0 < goal_approach_tolerance <= config.goal_tolerance):
            raise ValueError("goal approach tolerance must be positive and no larger than the task tolerance")
        self._policy = policy
        self._config = config
        self._limits = limits
        self._preprocessor = ScanPreprocessor(config, mount)
        self._goal_approach_tolerance_m = float(goal_approach_tolerance)
        self._previous = Velocity()
        self._clock: tuple[float, float] | None = None
        self._stamps: tuple[SensorStamp, SensorStamp] | None = None
        self._has_clock_rewound = False

    def reset_epoch(self) -> None:
        """Discard every time- and action-dependent value after a simulation reset."""
        self._previous = Velocity()
        self._clock = None
        self._stamps = None
        self._has_clock_rewound = False

    def tick(
        self, inputs: OfflineInputs | None, *, sim_time: float | None, monotonic_time: float | None
    ) -> ControlDecision:
        if self._has_clock_rewound:
            return self._stop(DecisionReason.CLOCK_REWOUND)
        if sim_time is None or monotonic_time is None or not (
            math.isfinite(sim_time) and math.isfinite(monotonic_time)
            and sim_time >= 0 and monotonic_time >= 0
        ):
            return self._stop(DecisionReason.INVALID_CLOCK)

        previous_clock = self._clock
        if previous_clock is not None:
            sim_delta = sim_time - previous_clock[0]
            wall_delta = monotonic_time - previous_clock[1]
            if sim_delta < 0 or wall_delta < 0:
                self._has_clock_rewound = True
                return self._stop(DecisionReason.CLOCK_REWOUND)
            self._clock = sim_time, monotonic_time
            if sim_delta <= _TIME_EPSILON:
                return self._stop(DecisionReason.CLOCK_STALLED)
            if max(sim_delta, wall_delta) > self._limits.max_tick_gap + _TIME_EPSILON:
                return self._stop(DecisionReason.MISSED_TICK)
            dt = min(sim_delta, wall_delta, self._config.dt)
        else:
            self._clock = sim_time, monotonic_time
            dt = 0.0

        if inputs is None:
            return self._stop(DecisionReason.NO_INPUT)
        stamp_error = self._validate_stamps(inputs.scan_stamp, inputs.pose_stamp, sim_time, monotonic_time)
        if stamp_error is not None:
            return self._stop(stamp_error)

        try:
            sample = self._preprocessor.build(inputs.scan, inputs.pose, inputs.goal)
        except (ValueError, TypeError, OverflowError):
            return self._stop(DecisionReason.INVALID_OBSERVATION)
        if sample.goal_distance <= self._goal_approach_tolerance_m:
            return self._stop(DecisionReason.GOAL_REACHED)
        # Use all beams, not just the eight policy rays. The last command is only a speed
        # estimate, so this margin is a provisional guard rather than a braking guarantee.
        speed = self._previous.linear
        clearance = max(self._limits.minimum_clearance, self._config.robot_radius)
        clearance += speed * self._limits.max_sample_age + speed**2 / (
            2.0 * self._limits.max_linear_acceleration
        )
        if sample.minimum_range <= clearance:
            return self._stop(DecisionReason.CLEARANCE_GUARD)
        if dt <= 0:
            return self._stop(DecisionReason.ARMING)

        try:
            action = self._policy.predict(sample.observation)
        except Exception:
            # Any ordinary model failure crosses this boundary as a stop decision.
            return self._stop(DecisionReason.POLICY_ERROR)
        try:
            action = np.asarray(action)
            if action.dtype.kind not in "fiu":
                raise ValueError("action is not real numeric data")
            policy_velocity = Velocity(*decode_action(action, self._config))
        except (ValueError, TypeError, OverflowError):
            return self._stop(DecisionReason.INVALID_ACTION)
        return self._apply_limits(policy_velocity, dt)

    def _validate_stamps(
        self, scan: SensorStamp, pose: SensorStamp, sim_time: float, monotonic_time: float
    ) -> DecisionReason | None:
        stamps = scan, pose
        for stamp in stamps:
            if not all(math.isfinite(value) and value >= 0 for value in (
                stamp.sim_time, stamp.received_at,
            )):
                return DecisionReason.INVALID_STAMP
            sim_age = sim_time - stamp.sim_time
            wall_age = monotonic_time - stamp.received_at
            if min(sim_age, wall_age) < -_TIME_EPSILON:
                return DecisionReason.INVALID_STAMP
            if max(sim_age, wall_age) > self._limits.max_sample_age + _TIME_EPSILON:
                return DecisionReason.STALE_INPUT
        if abs(scan.sim_time - pose.sim_time) > self._limits.max_sensor_skew + _TIME_EPSILON:
            return DecisionReason.UNSYNCHRONIZED_INPUT
        if self._stamps is not None and any(
            current.sim_time < previous.sim_time or current.received_at < previous.received_at
            for current, previous in zip(stamps, self._stamps, strict=True)
        ):
            return DecisionReason.INVALID_STAMP
        self._stamps = stamps
        return None

    def _apply_limits(self, policy_velocity: Velocity, dt: float) -> ControlDecision:
        limits = self._limits
        target = Velocity(
            min(policy_velocity.linear, limits.max_linear_velocity),
            float(np.clip(policy_velocity.angular, -limits.max_angular_velocity, limits.max_angular_velocity)),
        )
        linear_delta = limits.max_linear_acceleration * dt
        angular_delta = limits.max_angular_acceleration * dt
        self._previous = Velocity(
            float(np.clip(target.linear, self._previous.linear - linear_delta, self._previous.linear + linear_delta)),
            float(np.clip(target.angular, self._previous.angular - angular_delta, self._previous.angular + angular_delta)),
        )
        return ControlDecision(DecisionReason.APPLIED, self._previous, policy_velocity, target)

    def _stop(self, reason: DecisionReason) -> ControlDecision:
        # Hard-stop decisions bypass the normal slew limiter.
        self._previous = Velocity()
        return ControlDecision(reason)
