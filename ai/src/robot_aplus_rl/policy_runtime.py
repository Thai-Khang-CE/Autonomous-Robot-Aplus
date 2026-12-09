"""Deterministic CPU inference from a trusted, SHA-256-pinned SB3 checkpoint."""

from enum import StrEnum
from hashlib import sha256
from io import BytesIO
from pathlib import Path
from re import fullmatch

import numpy as np
import torch
from gymnasium.spaces import Box
from stable_baselines3 import PPO, SAC

from robot_aplus_rl.navigation_contract import action_space, observation_space


class PolicyType(StrEnum):
    PPO = "ppo"
    SAC = "sac"


class PolicyRuntime:
    def __init__(self, model: PPO | SAC) -> None:
        expected_spaces = (
            (model.observation_space, observation_space(8)),
            (model.action_space, action_space()),
        )
        for actual, expected in expected_spaces:
            if not isinstance(actual, Box) or actual.dtype != expected.dtype or actual != expected:
                raise ValueError("checkpoint spaces differ from the 11D observation / 2D action contract")
        self._model = model

    @classmethod
    def load(
        cls, path: str | Path, policy_type: PolicyType, *, expected_sha256: str
    ) -> "PolicyRuntime":
        """Load trusted bytes only. The digest confirms identity, not the safety of a ZIP."""
        if not fullmatch(r"[0-9a-fA-F]{64}", expected_sha256):
            raise ValueError("an independently verified SHA-256 is required")
        model_type = {PolicyType.PPO: PPO, PolicyType.SAC: SAC}[PolicyType(policy_type)]
        checkpoint = Path(path).read_bytes()
        if sha256(checkpoint).hexdigest() != expected_sha256.lower():
            raise ValueError("checkpoint SHA-256 mismatch")
        # Pass the bytes checked above so a subsequent filesystem change cannot affect the load.
        model = model_type.load(BytesIO(checkpoint), device="cpu", print_system_info=False)
        return cls(model)

    def predict(self, observation: np.ndarray) -> np.ndarray:
        observation = np.asarray(observation)
        if observation.dtype != np.float32 or not self._model.observation_space.contains(observation):
            raise ValueError("observation must be finite float32 within the 11D policy space")
        with torch.inference_mode():
            action, _ = self._model.predict(observation, deterministic=True)
        action = np.asarray(action)
        if action.dtype != np.float32 or not self._model.action_space.contains(action):
            raise ValueError("policy returned an invalid action")
        return action
