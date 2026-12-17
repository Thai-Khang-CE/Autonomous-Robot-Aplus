"""Fast unit/config regression tests executed by colcon test."""
import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace
import sys

import pytest
import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction

PKG_ROOT = Path(__file__).resolve().parents[1]
PLANNER_TOOLS = PKG_ROOT / 'tools' / 'global_planner'
sys.path.insert(0, str(PLANNER_TOOLS))
sys.path.insert(0, str(PKG_ROOT / 'test'))

import plan_metrics  # noqa: E402
import stationary  # noqa: E402


def _load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, str(path))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_nav2_params_core_safety_and_slam():
    params = yaml.safe_load((PKG_ROOT / 'config' / 'nav2_params.yaml').read_text())
    assert params['amcl']['ros__parameters']['set_initial_pose'] is True
    assert params['velocity_smoother']['ros__parameters']['feedback'] == 'OPEN_LOOP'
    cm = params['collision_monitor']['ros__parameters']
    assert 'PolygonStop' in cm['polygons']
    assert cm['PolygonStop']['action_type'] == 'stop'
    assert 'slam_toolbox' not in params
    slam = yaml.safe_load((PKG_ROOT / 'config' / 'slam.yaml').read_text())['slam_toolbox']['ros__parameters']
    assert slam['base_frame'] == 'base_footprint'
    assert slam['max_laser_range'] == 10.0


def test_local_controllers_share_goal_and_timing_constraints():
    config = PKG_ROOT / 'config'
    params = yaml.safe_load((config / 'nav2_params.yaml').read_text())
    server = params['controller_server']['ros__parameters']
    checker = server['general_goal_checker']
    xy_tolerance = checker['xy_goal_tolerance']
    profiles = config / 'controllers'
    dwb = yaml.safe_load((profiles / 'dwb.yaml').read_text())
    mppi = yaml.safe_load((profiles / 'mppi.yaml').read_text())
    rpp = yaml.safe_load((profiles / 'rpp.yaml').read_text())

    # RotateToGoal and the shared checker use the same position threshold.
    assert 0 < dwb['xy_goal_tolerance'] == xy_tolerance
    assert mppi['model_dt'] == pytest.approx(1.0 / server['controller_frequency'])
    handoff = mppi['GoalCritic']['threshold_to_consider']
    assert handoff == mppi['PathFollowCritic']['threshold_to_consider']
    assert xy_tolerance < mppi['GoalAngleCritic']['threshold_to_consider'] < handoff

    # Jazzy RPP uses the carrot distance to decide when to rotate to the goal yaw.
    if rpp['use_rotate_to_heading']:
        # Nominal angular braking distance, excluding latency and localization error.
        decel = -params['velocity_smoother']['ros__parameters']['max_decel'][2]
        omega = rpp['rotate_to_heading_angular_vel']
        assert decel > 0 and omega > 0
        assert omega**2 / (2 * decel) < checker['yaw_goal_tolerance']
        if rpp.get('use_velocity_scaled_lookahead_dist', False):
            assert xy_tolerance < rpp['min_lookahead_dist'] <= rpp['max_lookahead_dist']
        else:
            assert xy_tolerance < rpp['lookahead_dist']


def test_turn_settings_match_progress_and_goal_checkers():
    config = PKG_ROOT / 'config'
    nav = yaml.safe_load((config / 'nav2_params.yaml').read_text())
    server = nav['controller_server']['ros__parameters']
    dwb = yaml.safe_load((config / 'controllers/dwb.yaml').read_text())
    rpp = yaml.safe_load((config / 'controllers/rpp.yaml').read_text())
    # A small yaw reversal must not immediately re-enable the opposite turn.
    assert 'Oscillation' in dwb['critics']
    assert (server['progress_checker']['required_movement_angle'] <
            dwb['Oscillation.oscillation_reset_angle'] < math.pi)
    assert rpp['use_rotate_to_heading'] and rpp['stateful']
    assert server['general_goal_checker']['stateful']
    assert rpp['rotate_to_heading_angular_vel'] <= nav['velocity_smoother']['ros__parameters']['max_velocity'][2]


def test_dwb_turn_and_amcl_simulation_constraints():
    config = PKG_ROOT / 'config'
    params = yaml.safe_load((config / 'nav2_params.yaml').read_text())
    dwb = yaml.safe_load((config / 'controllers/dwb.yaml').read_text())
    smoother = params['velocity_smoother']['ros__parameters']
    # Allow a pure turn from rest but exclude almost stationary rollouts.
    assert dwb['min_vel_x'] == 0.0
    assert 0 < dwb['min_speed_xy'] < dwb['max_vel_x'] <= smoother['max_velocity'][0]
    assert 0 < dwb['min_speed_theta'] < dwb['max_vel_theta'] <= smoother['max_velocity'][2]
    assert dwb['vtheta_samples'] >= 3 and dwb['vtheta_samples'] % 2 == 1
    assert 'ObstacleFootprint' in dwb['critics'] and dwb['ObstacleFootprint.scale'] > 0
    amcl = params['amcl']['ros__parameters']
    slam = yaml.safe_load((config / 'slam.yaml').read_text())['slam_toolbox']['ros__parameters']
    assert amcl['laser_max_range'] == slam['max_laser_range']
    assert amcl['base_frame_id'] == slam['base_frame']
    assert 0 < amcl['update_min_d'] <= params['controller_server']['ros__parameters'][
        'general_goal_checker']['xy_goal_tolerance']
    assert 0 < amcl['update_min_a'] <= params['controller_server']['ros__parameters'][
        'general_goal_checker']['yaw_goal_tolerance']


def test_global_planning_rejects_case_insensitive_tf_conflict():
    mod = _load_module('global_planning_launch', PKG_ROOT / 'launch' / 'global_planning.launch.py')
    ctx = LaunchContext()
    ld = mod.generate_launch_description()
    for act in ld.entities:
        if isinstance(act, DeclareLaunchArgument):
            act.visit(ctx)
    ctx.launch_configurations['offline_test'] = 'True'
    ctx.launch_configurations['localize'] = 'true'
    opaque = [a for a in ld.entities if isinstance(a, OpaqueFunction)][0]
    with pytest.raises(ValueError, match='mutually exclusive'):
        opaque.execute(ctx)


def test_global_planning_gates_initialize_amcl_behind_auto_init_pose():
    mod = _load_module('global_planning_launch_2', PKG_ROOT / 'launch' / 'global_planning.launch.py')
    ld = mod.generate_launch_description()
    opaque = [a for a in ld.entities if isinstance(a, OpaqueFunction)][0]

    ctx_off = LaunchContext()
    for act in ld.entities:
        if isinstance(act, DeclareLaunchArgument):
            act.visit(ctx_off)
    ctx_off.launch_configurations['localize'] = 'true'
    ctx_off.launch_configurations['auto_init_pose'] = 'false'
    nodes_off = opaque.execute(ctx_off)
    execs_off = [getattr(n, '_Node__node_executable', None) for n in nodes_off]
    assert 'initialize_amcl.py' not in execs_off

    ctx_on = LaunchContext()
    for act in ld.entities:
        if isinstance(act, DeclareLaunchArgument):
            act.visit(ctx_on)
    ctx_on.launch_configurations['localize'] = 'true'
    ctx_on.launch_configurations['auto_init_pose'] = 'true'
    nodes_on = opaque.execute(ctx_on)
    execs_on = [getattr(n, '_Node__node_executable', None) for n in nodes_on]
    assert 'initialize_amcl.py' in execs_on


def test_stationary_yaw_sign_invariance_and_wrap():
    q_pos = SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)
    q_neg = SimpleNamespace(x=0.0, y=0.0, z=0.0, w=-1.0)
    assert math.isclose(stationary.yaw_of(q_pos), 0.0, abs_tol=1e-9)
    assert math.isclose(stationary.yaw_of(q_neg), 0.0, abs_tol=1e-9)
    assert math.isclose(stationary.angle_diff(math.pi - 0.01, -math.pi + 0.01), -0.02, abs_tol=1e-9)


def test_plan_metrics_obstacle_free_map():
    probe = object.__new__(plan_metrics.Probe)
    probe.radius = 0.222
    size = 200
    origin = SimpleNamespace(position=SimpleNamespace(x=-5.0, y=-5.0), orientation=SimpleNamespace(w=1.0))
    probe.raw = SimpleNamespace(
        metadata=SimpleNamespace(resolution=0.05, origin=origin, size_x=size, size_y=size),
        data=[0] * (size * size),
    )
    probe.grid = SimpleNamespace(
        info=SimpleNamespace(resolution=0.05, origin=origin, width=size, height=size),
        data=[0] * (size * size),
    )
    import numpy as np

    res = probe.measure(np.array([[-3.0, -3.0], [3.0, 3.0]]))
    assert math.isclose(res['length_m'], math.hypot(6.0, 6.0), rel_tol=1e-6)
    assert math.isclose(res['clearance_lb_m'], 1.995, abs_tol=1e-6)
    assert res['circle_ok'] is True
    assert res['center_ok'] is True


def test_slam_launch_rejects_missing_mapper_params(tmp_path):
    # A wrong file must fail before starting a mapper with upstream defaults.
    mod = _load_module('slam_launch_validation', PKG_ROOT / 'launch' / 'slam.launch.py')
    ctx = LaunchContext()
    for content in ('{}', 'slam_toolbox: {}', 'slam_toolbox: {ros__parameters: []}'):
        path = tmp_path / 'wrong.yaml'
        path.write_text(content)
        ctx.launch_configurations['slam_params_file'] = str(path)
        with pytest.raises(ValueError, match='slam_toolbox.ros__parameters'):
            mod.validate_slam_params(ctx)
    ctx.launch_configurations['slam_params_file'] = str(PKG_ROOT / 'config' / 'slam.yaml')
    assert mod.validate_slam_params(ctx) == []


def test_slam_params_cover_scan_sampling_and_map_saver():
    params = yaml.safe_load((PKG_ROOT / 'config' / 'slam.yaml').read_text())
    slam = params['slam_toolbox']['ros__parameters']
    assert slam['check_min_dist_and_heading_precisely'] is True
    assert slam['restamp_tf'] is True
    assert slam['minimum_travel_distance'] <= 0.2
    assert slam['minimum_travel_heading'] <= 0.2
    assert params['map_saver']['ros__parameters']['map_subscribe_transient_local'] is True
    for unused in ('scan_range_min', 'scan_range_max', 'scan_angle_min',
                   'scan_angle_max', 'scan_angle_increment', 'scan_use_inf'):
        assert unused not in slam


def test_slam_resume_rejects_missing_graph_and_start_pose(tmp_path):
    mod = _load_module('slam_resume_validation', PKG_ROOT / 'launch' / 'slam.launch.py')
    ctx = LaunchContext()
    graph = tmp_path / 'saved'
    params = {'slam_toolbox': {'ros__parameters': {'map_file_name': str(graph)}}}
    config = tmp_path / 'resume.yaml'
    config.write_text(yaml.safe_dump(params))
    ctx.launch_configurations['slam_params_file'] = str(config)
    with pytest.raises(FileNotFoundError):
        mod.validate_slam_params(ctx)
    Path(str(graph) + '.posegraph').touch()
    Path(str(graph) + '.data').touch()
    with pytest.raises(ValueError, match='map_start_pose'):
        mod.validate_slam_params(ctx)
    params['slam_toolbox']['ros__parameters']['map_start_pose'] = [0.0, 0.0, 0.0]
    config.write_text(yaml.safe_dump(params))
    assert mod.validate_slam_params(ctx) == []


def test_path_metrics_single_point_and_unknown_policy():
    import numpy as np
    probe = object.__new__(plan_metrics.Probe)
    probe.radius = 0.222
    origin = SimpleNamespace(position=SimpleNamespace(x=-1.0, y=-1.0), orientation=SimpleNamespace(w=1.0))
    probe.raw = SimpleNamespace(metadata=SimpleNamespace(resolution=0.1, origin=origin, size_x=20, size_y=20), data=[0]*400)
    probe.grid = SimpleNamespace(info=SimpleNamespace(resolution=0.1, origin=origin, width=20, height=20), data=[0]*400)
    measured = probe.measure(np.array([[0.0, 0.0]]))
    assert measured['length_m'] == 0 and measured['mean_raw'] == 0
    assert measured['center_ok'] and measured['circle_ok']
    probe.raw.data = [255]*400
    probe.grid.data = [-1]*400
    assert probe.measure(np.array([[0.0, 0.0]]))['center_ok'] is False
    allowed = probe.measure(np.array([[0.0, 0.0]]), allow_unknown=True)
    assert allowed['center_ok'] is True and allowed['circle_ok'] is False


def test_planner_cases_validate_names_and_coordinates(tmp_path):
    mod = _load_module('comparison_inputs', PLANNER_TOOLS / 'compare_planners.py')
    path = tmp_path / 'cases.yaml'
    path.write_text('cases: [{name: same_pose, start: [1, 2], goal: [1, 2, 0.5]}]')
    cases = mod.load_cases(path)
    assert cases[0]['start'] == [1.0, 2.0, 0.0]
    assert cases[0]['expected'] == 'success'
    for document in (
        'cases: [{name: bad, start: [.nan, 0], goal: [1, 2]}]',
        'cases: [{name: x, start: [0, 0], goal: [1, 2]}, {name: x, start: [0, 0], goal: [2, 3]}]',
        'cases: [{name: bad, start: [0], goal: [1, 2]}]',
    ):
        path.write_text(document)
        with pytest.raises(ValueError):
            mod.load_cases(path)


def test_report_excludes_warmup_and_failed_planning_duration():
    mod = _load_module('comparison_report', PLANNER_TOOLS / 'plot_plans.py')
    row = dict(case='test', planner='Dijkstra', phase='measured', status='4', error='0', poses='2',
               outcome_correct='True', path_valid='True', circle_ok='True', path_hash='same',
               time_ms='1.0', latency_ms='2.0', length_m='1.0', clearance_lb_m='0.5',
               mean_raw='0', cost_integral='0', start_err_m='0', end_err_m='0')
    failed = dict(row, status='6', error='208', poses='0', path_valid='False', circle_ok='',
                  path_hash='', time_ms='0', latency_ms='3.0', length_m='', clearance_lb_m='',
                  mean_raw='', cost_integral='', start_err_m='', end_err_m='')
    warmup = dict(row, phase='warmup', time_ms='1000')
    summary = mod.summarize([row, failed, warmup])[0]
    assert summary['requests'] == 2 and summary['action_successes'] == 1
    assert summary['time_ms_mean'] == 1.0 and summary['time_ms_n'] == 1
    assert summary['latency_ms_mean'] == 2.5
    assert summary['time_ms_std'] is None


def test_comparison_rejects_unequal_planner_tolerance():
    mod = _load_module('comparison_equivalence', PLANNER_TOOLS / 'compare_planners.py')
    params = {}
    for key, astar in [('Dijkstra', False), ('AStar', True)]:
        params.update({key + '.plugin': 'nav2_navfn_planner::NavfnPlanner',
                       key + '.use_astar': astar, key + '.tolerance': 0.05,
                       key + '.allow_unknown': False})
    assert mod.check_planners(params)['tolerance'] == 0.05
    params['AStar.tolerance'] = 0.1
    with pytest.raises(ValueError, match='equivalent'):
        mod.check_planners(params)


def test_stationary_amcl_waits_for_new_pose(monkeypatch):
    mod = _load_module('initialize_amcl', PKG_ROOT / 'tools/initialize_amcl.py')
    poses = [(3, 0)]
    stamps = iter([(3, 0), (3, 100)])
    monkeypatch.setattr(mod.rclpy, 'spin_once', lambda *args, **kwargs: poses.append(next(stamps)))
    assert mod._wait_for_pose(None, poses, (3, 0)) == (3, 100)
    with pytest.raises(TimeoutError, match='amcl_pose'):
        mod._wait_for_pose(None, poses, (3, 100), timeout=0)


def test_amcl_recovers_only_on_new_scans(monkeypatch):
    mod = _load_module('initialize_amcl', PKG_ROOT / 'tools/initialize_amcl.py')
    scans = [SimpleNamespace(sec=4, nanosec=0)]
    poses = [(4, 0)]
    calls = []
    node = SimpleNamespace(get_logger=lambda: SimpleNamespace(warning=lambda _: None))

    def delayed(node, poses, previous, timeout):
        if poses[-1] <= previous:
            scans[-1].sec += 1
            raise TimeoutError()
        return poses[-1]

    def refresh():
        calls.append(1)
        poses.append((5, 0))

    monkeypatch.setattr(mod, '_wait_for_pose', delayed)
    assert mod._fresh_pose(node, poses, scans, (4, 0), refresh) == (5, 0)
    assert calls == [1]

    def stalled(*args, **kwargs):
        raise TimeoutError()

    monkeypatch.setattr(mod, '_wait_for_pose', stalled)
    with pytest.raises(TimeoutError):
        mod._fresh_pose(node, poses, scans, (5, 0), refresh)
    assert calls == [1]
