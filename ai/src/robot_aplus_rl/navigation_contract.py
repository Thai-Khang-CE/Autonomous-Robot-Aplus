"""Shared numerical-policy observation and action contract."""

import math

import numpy as np
from gymnasium import spaces

from robot_aplus_rl.config import EnvConfig


def observation_space(num_rays: int) -> spaces.Box:
    low = np.concatenate([np.zeros(num_rays + 1), [-1.0, -1.0]]).astype(np.float32)
    return spaces.Box(low, np.ones(num_rays + 3, dtype=np.float32), dtype=np.float32)


def action_space() -> spaces.Box:
    return spaces.Box(-1.0, 1.0, shape=(2,), dtype=np.float32)


def encode_observation(
    ranges: np.ndarray, distance: float, bearing: float, config: EnvConfig
) -> np.ndarray:
    observation = np.empty(config.num_rays + 3, dtype=np.float32)
    observation[:config.num_rays] = np.clip(ranges / config.max_range, 0.0, 1.0)
    observation[config.num_rays] = np.clip(distance / config.world_diagonal, 0.0, 1.0)
    observation[-2:] = math.sin(bearing), math.cos(bearing)
    return observation


def decode_action(action: np.ndarray, config: EnvConfig) -> tuple[float, float]:
    normalized = np.asarray(action, dtype=np.float64)
    if normalized.shape != (2,) or not np.isfinite(normalized).all():
        raise ValueError("action must contain two finite values with shape (2,)")
    linear, angular = np.clip(normalized, -1.0, 1.0)
    return (
        float((linear + 1.0) / 2.0 * config.max_linear_velocity),
        float(angular * config.max_angular_velocity),
    )
