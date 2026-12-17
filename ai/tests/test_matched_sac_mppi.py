from pathlib import Path
import copy
import pytest
import yaml
from robot_aplus_rl import navigation_benchmark_plan as bp

ROOT = Path(__file__).resolve().parents[2]


def test_secondary_roster_is_separate_and_paired():
    protocol = yaml.safe_load((ROOT/'comparison/experiment_protocol.yaml').read_bytes())
    bench = protocol['benchmark']
    methods = bp._protocol_methods(bench)
    assert methods == ('nav2', 'sac')
    manifest = yaml.safe_load((ROOT/'comparison/manifest.yaml').read_bytes())
    held = [s for s in manifest['scenarios'] if s['split']=='held_out_test']
    assert len(held) == 60 and bp.digest(held) == bp.MATCHED_HASH
    assert bp._policy_runtime_profile(bench) == bp.QUALIFIED_C2_POLICY_RUNTIME_PROFILE
    with pytest.raises(bp.BenchmarkPlanError):
        bp.require_gazebo_motion_authorization(protocol)
    with pytest.raises(bp.BenchmarkPlanError):
        bp._protocol_methods(dict(bench, held_out_test_scenario_list_sha256='0'*64))
    with pytest.raises(bp.BenchmarkPlanError):
        bp.validate_policy_runtime_profile({'methods':list(methods),'policy_runtime_profile':bench['policy_runtime_profile']},
                                           'nav2',dict(bench['policy_runtime_profile'],command_source_deadline_ns=300000000))


def test_controller_limits_and_localization_are_shared():
    original = yaml.safe_load((ROOT/'comparison/mppi.yaml').read_bytes())
    bp.validate_matched_controller(original, ROOT)
    for field in ('vx_max','wz_max','ax_max','az_max'):
        config = copy.deepcopy(original)
        config['controller_server']['ros__parameters']['FollowPath'][field] *= 2
        with pytest.raises(bp.BenchmarkPlanError):
            bp.validate_matched_controller(config, ROOT)
    with pytest.raises(bp.BenchmarkPlanError):
        bp.validate_matched_controller(dict(original, amcl={}), ROOT)
