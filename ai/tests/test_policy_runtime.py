from hashlib import sha256

import numpy as np
import pytest
from stable_baselines3 import PPO, SAC

from robot_aplus_rl import Navigation2DEnv
from robot_aplus_rl.policy_runtime import PolicyRuntime, PolicyType


@pytest.mark.parametrize(
    "algorithm, model_type, options",
    [(PolicyType.PPO, PPO, {"n_steps": 8, "batch_size": 8}),
     (PolicyType.SAC, SAC, {"buffer_size": 16})],
)
def test_runtime_loads_deterministically_without_training(env, tmp_path, algorithm, model_type, options):
    model = model_type("MlpPolicy", env, device="cpu", seed=0, **options)
    checkpoint = tmp_path / "model.zip"
    model.save(checkpoint)
    digest = sha256(checkpoint.read_bytes()).hexdigest()
    runtime = PolicyRuntime.load(checkpoint, algorithm, expected_sha256=digest.upper())
    observation, _ = env.reset(seed=0)

    expected, _ = model.predict(observation, deterministic=True)
    np.testing.assert_array_equal(runtime.predict(observation), expected)
    np.testing.assert_array_equal(runtime.predict(observation), expected)
    assert sha256(checkpoint.read_bytes()).hexdigest() == digest
    for invalid in (
        observation.astype(np.float64), observation.reshape(1, 11),
        np.full(11, np.nan, dtype=np.float32), np.full(11, 2, dtype=np.float32),
    ):
        with pytest.raises(ValueError, match="observation"):
            runtime.predict(invalid)


def test_digest_is_checked_before_sb3_loader(tmp_path, monkeypatch):
    checkpoint = tmp_path / "placeholder.zip"
    checkpoint.write_bytes(b"not an SB3 checkpoint")

    def unexpected_load(*args, **kwargs):
        pytest.fail("SB3 load was called with unverified input")

    monkeypatch.setattr(PPO, "load", unexpected_load)
    with pytest.raises(ValueError, match="mismatch"):
        PolicyRuntime.load(checkpoint, PolicyType.PPO, expected_sha256="0" * 64)
    with pytest.raises(ValueError, match="required"):
        PolicyRuntime.load(checkpoint, PolicyType.PPO, expected_sha256="not-a-digest")


def test_checkpoint_contract_rejects_different_spaces(cfg):
    from dataclasses import replace

    model = PPO(
        "MlpPolicy", Navigation2DEnv(replace(cfg, num_rays=4)),
        device="cpu", n_steps=8, batch_size=8,
    )
    with pytest.raises(ValueError, match="checkpoint spaces"):
        PolicyRuntime(model)


def test_runtime_rejects_invalid_model_output(env, monkeypatch):
    model = SAC("MlpPolicy", env, device="cpu", buffer_size=16)
    runtime = PolicyRuntime(model)
    observation, _ = env.reset(seed=0)
    monkeypatch.setattr(model, "predict", lambda *args, **kwargs: (
        np.array([np.nan, 0.0], dtype=np.float32), None
    ))
    with pytest.raises(ValueError, match="invalid action"):
        runtime.predict(observation)
