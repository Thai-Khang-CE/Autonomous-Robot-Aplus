import math
from pathlib import Path
import sys
import pytest
from robot_aplus_rl.bounded_motion import navigation_pilot_window_is_valid


def fields():
    return dict(is_benchmark_navigation=True,is_navigation_episode=True,
                method_count=1,max_linear_mps=.07,max_angular_radps=.15)


@pytest.mark.parametrize("duration",[5.,15.,45.,60.])
def test_navigation_pilot_is_separate_from_benchmark(duration):
    assert navigation_pilot_window_is_valid(duration,**fields())


@pytest.mark.parametrize("duration",[0.,2.5,60.0001,math.nan,math.inf,True,None,"5",10**1000])
def test_unsafe_or_ambiguous_navigation_window_rejected(duration):
    assert not navigation_pilot_window_is_valid(duration,**fields())


@pytest.mark.parametrize("change",[dict(method_count=0),dict(method_count=2),dict(method_count=True),
 dict(max_linear_mps=.070001),dict(max_angular_radps=.150001),dict(max_linear_mps=0),
 dict(is_benchmark_navigation=False),dict(is_navigation_episode=False)])
def test_pilot_requires_qualified_caps_and_one_explicit_method(change):
    assert not navigation_pilot_window_is_valid(5.,**(fields()|change))


@pytest.mark.parametrize("changes",[dict(navigation_pilot_window_s=2.5),dict(navigation_pilot_window_s=61.),
 dict(navigation_pilot_window_s=True),dict(policy_max_linear_mps=.08),
 dict(navigation_episode=False),dict(benchmark_navigation=False),dict(episode_timeout_sim_s=10.)])
def test_runner_rejects_invalid_pilot_without_ros_start(tmp_path,changes):
    pytest.importorskip("rclpy")
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
    from verify_stage_c_navigation_prearm import run
    class Untouched:
        def resolve(self):raise AssertionError("output boundary reached")
    opts=dict(algorithm="sac",navigation_pilot_window_s=5.,navigation_episode=True,
              benchmark_navigation=True,policy_max_linear_mps=.07,policy_max_angular_radps=.15)
    with pytest.raises(ValueError):run(tmp_path/"absent.yaml","fixture",Untouched(),**(opts|changes))
