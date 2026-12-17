"""The AMCL terminal fixture reuses120-sim-second drain with no active controller."""
from pathlib import Path

import pytest

import verify_navigation_safety as harness


class BeforeRuntime(Exception):
    pass


def valid_options(**changes):
    value=dict(terminal_drain_zero_only=True,benchmark_navigation=True,
               navigation_episode=True,amcl_goal_assistance_enabled=True,
               nav2_composed=True)
    value.update(changes)
    return value


@pytest.mark.parametrize("changes",[
    {"navigation_method":"nav2","amcl_goal_assistance_enabled":False},
    {},
])
def test_only_explicit_zero_only_terminal_profiles_reach_source_capture(tmp_path,monkeypatch,changes):
    def reject_side_effects(*args,**kwargs):
        raise BeforeRuntime()
    monkeypatch.setattr(harness,"capture_runtime_source_identity",reject_side_effects)
    with pytest.raises(BeforeRuntime):
        harness.run(Path("missing"),"scenario",tmp_path/"unused",**valid_options(**changes))
    assert not (tmp_path/"unused").exists()


@pytest.mark.parametrize("changes",[
    {"terminal_drain_zero_only":False},{"benchmark_navigation":False},
    {"navigation_episode":False},{"amcl_goal_assistance_enabled":False},
    {"algorithm":"sac"},{"navigation_method":"nav2"},
    {"pulse_duration_s":.1,"pulse_linear_mps":.01},
    {"pulse_linear_mps":.01},{"pulse_angular_radps":.01},
    {"prearm_only":True},{"benchmark_plan_path":Path("plan")},
    {"episode_timeout_sim_s":119.0},{"exercise_external_abort_guard":True},
])
def test_terminal_amcl_profile_cannot_enable_a_controller_or_relax_timeout(tmp_path,changes):
    with pytest.raises(ValueError):
        harness.run(Path("missing"),"scenario",tmp_path/"unused",**valid_options(**changes))
    assert not (tmp_path/"unused").exists()
