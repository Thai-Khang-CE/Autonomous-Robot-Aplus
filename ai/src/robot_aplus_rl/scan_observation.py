"""Offline LaserScan preprocessing for the numerical policy."""

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from robot_aplus_rl.config import EnvConfig
from robot_aplus_rl.geometry import TWO_PI, goal_distance_and_bearing
from robot_aplus_rl.navigation_contract import encode_observation
from robot_aplus_rl.sensors import ray_angles


ANGLE_TIE_TOLERANCE_RAD = 1e-6
RAY_SELECTION_RULE = (
    "For each direction, select sample(s) with minimum angular error; "
    "reduce only samples tied within 1e-6 rad by minimum range. "
    "This is not a minimum over a wide angular sector."
)


@dataclass(frozen=True)
class LaserScan:
    frame_id: str
    ranges: Sequence[float] | np.ndarray
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float
    angle_max: float | None = None


@dataclass(frozen=True)
class PlanarPose:
    frame_id: str
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class PlanarGoal:
    frame_id: str
    x: float
    y: float


@dataclass(frozen=True)
class ScanMount:
    """Planar transform of lidar coordinates into the base frame."""

    frame_id: str = "lidar_link"
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    is_positive_infinity_no_return: bool = False

    def __post_init__(self) -> None:
        if not self.frame_id or not math.isfinite(self.yaw):
            raise ValueError("scan mounting frame and finite yaw are required")
        if self.x != 0.0 or self.y != 0.0:
            raise ValueError("translated lidar mounts require an occlusion-aware mapping")


@dataclass(frozen=True)
class ScanObservation:
    observation: np.ndarray
    minimum_range: float
    goal_distance: float


class ScanPreprocessor:
    def __init__(self, config: EnvConfig, mount: ScanMount = ScanMount()) -> None:
        if config.num_rays != 8 or not all(
            math.isfinite(value) for value in (config.max_range, config.world_diagonal)
        ):
            raise ValueError("the policy requires eight rays and finite normalization scales")
        self._config = config
        self._mount = mount
        self._headings = ray_angles(config.num_rays)

    def build(self, scan: LaserScan, pose: PlanarPose, goal: PlanarGoal) -> ScanObservation:
        if not pose.frame_id or pose.frame_id != goal.frame_id:
            raise ValueError("pose and goal must share a frame")
        if not all(math.isfinite(value) for value in (pose.x, pose.y, pose.yaw, goal.x, goal.y)):
            raise ValueError("pose and goal must be finite")

        ranges, angles = self._validate_scan(scan)
        errors = np.abs((angles - self._headings[:, None] + math.pi) % TWO_PI - math.pi)
        # On a tie, choose the shorter return, including duplicate endpoints at the scan seam.
        closest = errors <= errors.min(axis=1, keepdims=True) + ANGLE_TIE_TOLERANCE_RAD
        rays = np.where(closest, ranges, np.inf).min(axis=1)
        distance, bearing = goal_distance_and_bearing(pose.x, pose.y, pose.yaw, goal.x, goal.y)
        if not math.isfinite(distance):
            raise ValueError("relative goal distance must be finite")
        return ScanObservation(
            encode_observation(rays, distance, bearing, self._config),
            float(ranges.min()),
            distance,
        )

    def _validate_scan(self, scan: LaserScan) -> tuple[np.ndarray, np.ndarray]:
        if scan.frame_id != self._mount.frame_id:
            raise ValueError("unexpected laser frame")
        metadata = (scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max)
        if not all(math.isfinite(value) for value in metadata):
            raise ValueError("scan metadata must be finite")
        if not 0 <= scan.range_min < self._config.max_range <= scan.range_max:
            raise ValueError("scan range does not support the policy clipping distance")

        ranges = np.asarray(scan.ranges)
        if ranges.dtype.kind not in "fiu":
            raise ValueError("scan ranges must be real numeric data")
        ranges = ranges.astype(np.float64, copy=False)
        step = abs(scan.angle_increment)
        if ranges.ndim != 1 or not 0 < step <= TWO_PI / self._config.num_rays + 1e-6:
            raise ValueError("scan must be one-dimensional with adequate angular resolution")
        span = (len(ranges) - 1) * step
        if span > TWO_PI + 1e-5 or span + step < TWO_PI - 1e-5:
            raise ValueError("the policy requires full-circle scan coverage")

        if scan.angle_max is not None:
            last_angle = scan.angle_min + (len(ranges) - 1) * scan.angle_increment
            if not math.isclose(scan.angle_max, last_angle, rel_tol=0.0, abs_tol=1e-5):
                raise ValueError("scan angle_max disagrees with the sample count and increment")

        if self._mount.is_positive_infinity_no_return:
            ranges = np.where(np.isposinf(ranges), scan.range_max, ranges)
        if (
            not np.isfinite(ranges).all()
            or (ranges < scan.range_min).any()
            or (ranges > scan.range_max).any()
        ):
            raise ValueError("scan contains an invalid return")
        angles = (
            scan.angle_min % TWO_PI + self._mount.yaw % TWO_PI
            + np.arange(len(ranges)) * scan.angle_increment
        )
        return ranges, angles
