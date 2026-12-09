"""Explicit AMCL-assisted goal estimation; no simulator ground-truth inputs.

TF expiry stamps and localization correction stamps have different meanings.
This module is ROS-independent so the shared safety and policy input readers can
validate the same contract without depending on either process being healthy.
"""
from dataclasses import dataclass, fields
import math
from typing import Sequence
from collections.abc import Mapping

import numpy as np


@dataclass(frozen=True)
class LocalizationContract:
    maximum_receipt_age_s: float = 0.300
    maximum_measurement_age_sim_s: float = 0.300
    maximum_sensor_skew_sim_s: float = 0.150
    maximum_travel_without_correction_m: float = 0.050
    maximum_rotation_without_correction_rad: float = 0.100
    maximum_position_std_m: float = 0.250
    maximum_yaw_std_rad: float = 0.250
    maximum_correction_translation_m: float = 0.250
    maximum_correction_rotation_rad: float = 0.250

    def __post_init__(self) -> None:
        if not all(type(getattr(self, item.name)) in (float, int)
                   and math.isfinite(getattr(self, item.name)) and getattr(self, item.name)>0
                   for item in fields(self)):
            raise ValueError("localization contract limits must be positive and finite")


@dataclass(frozen=True)
class MapOdomEstimate:
    x_m: float
    y_m: float
    yaw_rad: float
    scan_sim_s: float
    received_wall_s: float
    epoch: int
    publisher_gid: str


@dataclass(frozen=True)
class LocalizationCorrection:
    scan_sim_s: float
    received_wall_s: float
    epoch: int
    odom_x_m: float
    odom_y_m: float
    odom_yaw_rad: float
    covariance: tuple[float, ...]


def angle_difference(first: float, second: float) -> float:
    return math.atan2(math.sin(first-second),math.cos(first-second))


def goal_in_odometry_frame(
    goal_map_x_m: float, goal_map_y_m: float, estimate: MapOdomEstimate,
) -> tuple[float,float]:
    """Invert map->odom SE(2); keep the task goal fixed in map coordinates."""
    values=(goal_map_x_m,goal_map_y_m,estimate.x_m,estimate.y_m,estimate.yaw_rad)
    if not all(math.isfinite(v) for v in values):
        raise ValueError("map goal and transform must be finite")
    dx,dy=goal_map_x_m-estimate.x_m,goal_map_y_m-estimate.y_m
    c,s=math.cos(estimate.yaw_rad),math.sin(estimate.yaw_rad)
    return c*dx+s*dy,-s*dx+c*dy


def localization_covariance_is_valid(
    covariance: Sequence[float], contract: LocalizationContract=LocalizationContract(),
) -> bool:
    """Validate planar x/y/yaw covariance, including PSD and correlations."""
    try:
        values=np.asarray(covariance,dtype=np.float64)
        if values.shape!=(36,) or not np.isfinite(values).all():return False
        full=values.reshape(6,6)
        indices=[0,1,5]
        planar=full[np.ix_(indices,indices)]
        if not np.allclose(planar,planar.T,atol=1e-9,rtol=0):return False
        if np.linalg.eigvalsh(planar).min() < -1e-10:return False
        return bool(np.linalg.eigvalsh(planar[:2,:2]).max() <= contract.maximum_position_std_m**2
                    and planar[2,2]<=contract.maximum_yaw_std_rad**2)
    except (TypeError,ValueError,OverflowError,np.linalg.LinAlgError):
        return False


def localization_rejection_reason(
    estimate: MapOdomEstimate | None, correction: LocalizationCorrection | None, *,
    now_wall_s: float, current_sim_s: float, epoch: int,
    epoch_started_wall_s: float, expected_publisher_gid: str | None,
    odom_x_m: float, odom_y_m: float, odom_yaw_rad: float, odom_sim_s: float,
    scan_sim_s: float, contract: LocalizationContract=LocalizationContract(),
) -> str | None:
    if estimate is None or correction is None or not expected_publisher_gid:
        return "localization_missing"
    values=(now_wall_s,current_sim_s,epoch_started_wall_s,odom_x_m,odom_y_m,odom_yaw_rad,
            odom_sim_s,scan_sim_s,estimate.x_m,estimate.y_m,estimate.yaw_rad,
            estimate.scan_sim_s,estimate.received_wall_s,correction.scan_sim_s,
            correction.received_wall_s,correction.odom_x_m,correction.odom_y_m,
            correction.odom_yaw_rad)
    if not all(math.isfinite(v) for v in values):return "localization_nonfinite"
    if estimate.epoch!=epoch or correction.epoch!=epoch:return "localization_previous_epoch"
    if estimate.publisher_gid!=expected_publisher_gid:return "localization_publisher_changed"
    if not epoch_started_wall_s <= estimate.received_wall_s <= now_wall_s:
        return "localization_receipt_outside_epoch"
    if not epoch_started_wall_s <= correction.received_wall_s <= now_wall_s:
        return "localization_correction_outside_epoch"
    if now_wall_s-estimate.received_wall_s > contract.maximum_receipt_age_s:
        return "localization_stream_stale"
    # estimate.scan_sim_s is the underlying scan stamp, not postdated TF expiry.
    if not 0.0 <= current_sim_s-estimate.scan_sim_s <= contract.maximum_measurement_age_sim_s:
        return "localization_measurement_stale_or_future"
    if (abs(estimate.scan_sim_s-odom_sim_s)>contract.maximum_sensor_skew_sim_s
            or abs(estimate.scan_sim_s-scan_sim_s)>contract.maximum_sensor_skew_sim_s):
        return "localization_sensor_skew"
    if not 0.0 <= correction.scan_sim_s <= estimate.scan_sim_s+1e-9:
        return "localization_correction_stamp_invalid"
    if not localization_covariance_is_valid(correction.covariance,contract):
        return "localization_covariance_invalid"
    # AMCL can process a scan and renew TF without running a filter correction.
    # Bound dead reckoning by observed motion, not a fictitious 300 ms pose rate.
    if math.hypot(odom_x_m-correction.odom_x_m,odom_y_m-correction.odom_y_m) > contract.maximum_travel_without_correction_m:
        return "localization_correction_travel_exceeded"
    if abs(angle_difference(odom_yaw_rad,correction.odom_yaw_rad)) > contract.maximum_rotation_without_correction_rad:
        return "localization_correction_rotation_exceeded"
    return None


def localization_correction_is_discontinuous(
    previous: MapOdomEstimate, current: MapOdomEstimate,
    contract: LocalizationContract=LocalizationContract(),
) -> bool:
    return (previous.epoch!=current.epoch or previous.publisher_gid!=current.publisher_gid
            or math.hypot(current.x_m-previous.x_m,current.y_m-previous.y_m)>contract.maximum_correction_translation_m
            or abs(angle_difference(current.yaw_rad,previous.yaw_rad))>contract.maximum_correction_rotation_rad)


def message_publisher_gid(info: object) -> str | None:
    """Read the installed Jazzy take metadata mapping without assuming an object.

    This is endpoint identity only; no cross-clock elapsed time is inferred from
    the middleware's other timestamp fields. Invalid metadata fails closed.
    """
    if not isinstance(info, Mapping):
        return None
    value=info.get("publisher_gid")
    if not isinstance(value,(bytes,bytearray,list,tuple)):
        return None
    if len(value) not in (16,24) or any(type(v) is not int or not 0<=v<=255 for v in value):
        return None
    raw=bytes(value)
    return raw.hex() if any(raw) else None
