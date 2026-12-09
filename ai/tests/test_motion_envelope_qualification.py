import math
from pathlib import Path
import sys
import pytest
from robot_aplus_rl.bounded_motion import motion_envelope_qualification_is_valid, bounded_motion_window_is_valid


def fields():
    return dict(linear_mps=0.07, angular_radps=0.15, is_benchmark_navigation=True,
                has_external_abort_guard=True, has_scheduled_stop=True,
                is_policy_controlled=False, is_navigation_episode=False,
                has_navigation_method=False)


@pytest.mark.parametrize("v,w", [(0.05,0.1),(0.07,0.15),(0.07,-0.15),(0.07,0),(0,0.15),(0,-0.15)])
def test_explicit_synthetic_envelope(v,w):
    assert motion_envelope_qualification_is_valid(1.5, **(fields() | dict(linear_mps=v,angular_radps=w)))
    assert not bounded_motion_window_is_valid(1.5,policy_controlled=False)


@pytest.mark.parametrize("changes", [dict(linear_mps=.070001),dict(angular_radps=.150001),
    dict(linear_mps=-.01),dict(linear_mps=True),dict(angular_radps=math.nan),
    dict(linear_mps=0,angular_radps=0),dict(is_benchmark_navigation=False),
    dict(has_external_abort_guard=False),dict(has_scheduled_stop=False),
    dict(is_policy_controlled=True),dict(is_navigation_episode=True),dict(has_navigation_method=True)])
def test_qualification_requires_independent_stops_and_synthetic_mode(changes):
    assert not motion_envelope_qualification_is_valid(1.5,**(fields() | changes))


@pytest.mark.parametrize("duration", [.5,1.500001,math.nan,math.inf,True,None,"1.0"])
def test_qualification_rejects_unsupported_window(duration):
    assert not motion_envelope_qualification_is_valid(duration,**fields())


@pytest.mark.parametrize("changes", [dict(scheduled_stop=False),dict(pulse_duration_s=1.500001),
    dict(pulse_linear_mps=.071),dict(pulse_angular_radps=.151),
    dict(algorithm="sac"),dict(navigation_episode=True),dict(exercise_external_abort_guard=False)])
def test_runner_rejects_before_ros_start(tmp_path,changes):
    pytest.importorskip("rclpy")
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
    from verify_stage_c_navigation_prearm import run
    class UntouchedOutput:
        def resolve(self):
            raise AssertionError("output must remain untouched")
    options=dict(qualify_motion_envelope=True,pulse_duration_s=1.5,
        pulse_linear_mps=.07,pulse_angular_radps=.15,benchmark_navigation=True,
        exercise_external_abort_guard=True,scheduled_stop=True,
        policy_max_linear_mps=.07,policy_max_angular_radps=.15)
    with pytest.raises(ValueError):
        run(tmp_path/"absent.yaml","fixture",UntouchedOutput(),**(options | changes))


@pytest.mark.parametrize("duration", [.6,1.0,1.5])
def test_longer_pulse_retains_original_ack_budget_without_extending_controller_bound(duration):
    from robot_aplus_rl.bounded_motion import scheduled_pulse_coordination_delay_s
    delay=scheduled_pulse_coordination_delay_s(duration,is_qualification=True)
    assert delay-duration == pytest.approx(1.5)
    assert delay <= 3.0
    # Historical failure used only .5 s, smaller than the measured .515 s handoff.
    assert .515 < delay-duration
    assert scheduled_pulse_coordination_delay_s(.5,is_qualification=False)==2.0


@pytest.mark.parametrize("duration", [.5,1.500001,math.inf,True])
def test_schedule_planning_rejects_unknown_pulse_bounds(duration):
    from robot_aplus_rl.bounded_motion import scheduled_pulse_coordination_delay_s
    with pytest.raises(ValueError):
        scheduled_pulse_coordination_delay_s(duration,is_qualification=True)
