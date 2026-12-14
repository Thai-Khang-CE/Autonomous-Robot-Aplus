"""Extended observation is confined to the existing AMCL zero-only abort fixture."""
from pathlib import Path

import pytest

import verify_navigation_safety as harness


class ReachedSourceCapture(Exception):
    pass


def options(**changes):
    args=dict(zero_command_observation_s=10.0,benchmark_navigation=True,
              amcl_goal_assistance_enabled=True,exercise_external_abort_guard=True,
              nav2_composed=True)
    args.update(changes)
    return args


@pytest.mark.parametrize("value",[False,0.0,-1.0,120.001,float("inf"),float("nan"),"10"])
def test_invalid_duration_is_rejected_without_output(tmp_path,value):
    with pytest.raises(ValueError):
        harness.run(Path("missing"),"fixture",tmp_path/"unused",
                    **options(zero_command_observation_s=value))
    assert not (tmp_path/"unused").exists()


@pytest.mark.parametrize("changes",[
    {"algorithm":"sac"},{"navigation_method":"nav2"},{"navigation_episode":True},
    {"prearm_only":True},{"amcl_goal_assistance_enabled":False},
    {"benchmark_navigation":False},{"exercise_external_abort_guard":False},
    {"pulse_duration_s":.1,"pulse_linear_mps":.01},{"scheduled_stop":True},
    {"localization_loss_qualification":True},{"benchmark_plan_path":Path("plan")},
])
def test_extension_rejects_motion_or_unowned_modes(tmp_path,changes):
    with pytest.raises(ValueError):
        harness.run(Path("missing"),"fixture",tmp_path/"unused",**options(**changes))
    assert not (tmp_path/"unused").exists()


@pytest.mark.parametrize("duration",[1.0,10.0,120.0])
def test_exact_zero_only_arguments_pass_guards_before_any_runtime_side_effect(tmp_path,monkeypatch,duration):
    def stop_before_runtime(*args,**kwargs):
        raise ReachedSourceCapture()
    monkeypatch.setattr(harness,"capture_runtime_source_identity",stop_before_runtime)
    with pytest.raises(ReachedSourceCapture):
        harness.run(Path("missing"),"fixture",tmp_path/"unused",
                    **options(zero_command_observation_s=duration))
    assert not (tmp_path/"unused").exists()
