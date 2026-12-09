"""The fault fixture is opt-in, zero-only and cannot start a policy."""
from pathlib import Path

import pytest

from verify_stage_c_navigation_prearm import run


@pytest.mark.parametrize("overrides", [
    {}, {"algorithm": "sac"}, {"navigation_method": "nav2"},
    {"navigation_episode": True}, {"pulse_duration_s": .1, "pulse_linear_mps": .01},
    {"exercise_external_abort_guard": False}, {"nav2_composed": False},
    {"amcl_goal_assistance_enabled": False}, {"benchmark_navigation": False},
])
def test_fault_fixture_rejects_nonzero_or_unowned_context(tmp_path, overrides):
    args = dict(localization_loss_qualification=True, amcl_goal_assistance_enabled=True,
                benchmark_navigation=True, exercise_external_abort_guard=True,
                nav2_composed=True)
    args.update(overrides)
    if not overrides:
        args["localization_loss_qualification"] = "yes"
    with pytest.raises(ValueError):
        run(Path("does-not-exist"), "not-a-scenario", tmp_path / "unused", **args)
    assert not (tmp_path / "unused").exists()
