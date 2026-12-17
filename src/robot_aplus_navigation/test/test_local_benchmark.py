"""Regression checks for the paired AStar and FollowPath benchmark."""
from collections import Counter
from pathlib import Path
import sys

import numpy as np
import pytest

TOOLS = Path(__file__).resolve().parents[1] / 'tools' / 'local_controller'
sys.path.insert(0, str(TOOLS))

from benchmark import plan
from metrics import clearance, distances, motion
from report import check, key, write_markdown


def test_balanced_and_paired_schedule():
    routes = [dict(world=f'indoor_{split}_{i:02d}', case=f'route_{j:02d}', split=split,
                   start_x=1, start_y=-1, goal_x=2, goal_y=2)
              for split, count, size in [('validation', 3, 3), ('test', 28, 10)]
              for i in range(count) for j in range(size)]
    for phase, n in [('pilot', 27), ('official', 4200), ('official252', 252), ('official420', 420)]:
        jobs = list(plan(routes, phase))
        assert len(set(map(key, jobs))) == len(jobs) == n
        assert Counter(j['mode'] for j in jobs) == dict.fromkeys(['dwb', 'mppi', 'rpp'], n//3)
        if phase in ('official252', 'official420'):
            assert len({j['world'] for j in jobs}) == 28
            assert {j['repeat'] for j in jobs} == {1}
            cases = {'01', '02', '08'} if n == 252 else {'01', '02', '04', '06', '08'}
            assert {j['route'][-2:] for j in jobs} == cases
            with pytest.raises(ValueError):
                list(plan(routes[:-2], phase))
        for i in range(0, n, 3):
            group = jobs[i:i+3]
            assert len({j['seed'] for j in group}) == 1
            assert len({j['route'] for j in group}) == 1
            assert len({j['mode'] for j in group}) == 3


def test_error_is_measured_to_segments():
    path = np.array([[0, 0], [0, 0], [2, 0], [2, 2]])
    d, tangent = distances(np.array([[1, .2], [2, 1], [3, 3]]), path)
    np.testing.assert_allclose(d, [.2, 0, np.sqrt(2)])
    np.testing.assert_allclose(tangent, [0, np.pi/2, np.pi/2])


def test_rotating_footprint_and_intersections():
    fp = np.array([[.2, .1], [-.2, .1], [-.2, -.1], [.2, -.1]])
    boxes = [(np.array([1, 0]), np.array([.1, .3]))]
    poses = np.array([[0., 0., 0.], [0., 0., np.pi/2], [1., 0., 0.],
                      [0., 1., 0.], [1., 0., np.pi/4]])
    np.testing.assert_allclose(clearance(poses, fp, boxes), [.7, .8, 0, np.hypot(.7, .6), 0])


def test_stationary_and_constant_velocity():
    values = motion(np.full(30, .2), np.zeros(30), .05, 'v_')
    assert all(v == 0 for v in values.values())


@pytest.mark.parametrize('bad', [dict(contacts=1), dict(status=6), dict(goal_m=.151),
                                 dict(elapsed=31.), dict(settled=False), dict(yaw_rad=.151)])
def test_false_success_rejected(bad):
    job = dict(route='test', repeat=1, mode='dwb')
    row = dict(**job, status=4, error=0, contacts=0, settled=True, elapsed=10., timeout=30.,
               outcome='success', goal_m=.15, yaw_rad=.15, max_sample_gap=.05,
               cmd_vel_nav_count=200, cmd_vel_smoothed_count=200, cmd_vel_count=200)
    check(job, row)
    with pytest.raises(ValueError):
        check(job, {**row, **bad})


def test_gap_archives_success_and_failure_equally(tmp_path):
    from benchmark import complete_samples
    for outcome in ('success', 'stuck'):
        folder = tmp_path / outcome
        folder.mkdir()
        result = folder / 'result.json'
        result.write_text(outcome)
        poses = folder / 'poses.csv'
        poses.write_text('sim_s\n5.1\n5.3\n5.35\n')
        assert complete_samples(result)
        poses.write_text('sim_s\n5.1\n6.2\n')
        assert not complete_samples(result)
        assert (folder / 'incomplete.json').read_text() == outcome
        assert (folder / 'infra_error.txt').is_file()


def test_map_cell_centers_and_image_orientation():
    from prepare import rasterize
    # Include a box narrower than one original cell. Its extent must come from SDF.
    boxes = [([-.125, .025], [.015, .015]), ([.05, -.05], [.04, .04])]
    origin = [-.2, -.1, 0.]
    coarse = rasterize(boxes, (2, 3), origin, .1)
    fine = rasterize(boxes, (4, 6), origin, .05)
    np.testing.assert_array_equal(np.argwhere(coarse == 0), [[1, 2]])
    np.testing.assert_array_equal(np.argwhere(fine == 0),
                                  [[1, 1], [2, 4], [2, 5], [3, 4], [3, 5]])


def test_prepare_map_preserves_original_and_rejects_mismatch(tmp_path):
    from PIL import Image
    import yaml
    from prepare import prepare_map
    folder = tmp_path / 'world'
    folder.mkdir()
    path = folder / 'world.map.yaml'
    path.write_text(yaml.safe_dump(dict(image='world.pgm', mode='trinary', negate=0,
                                        origin=[0., 0., 0.], resolution=.1)))
    (folder / 'world.sdf').write_text("""
        <sdf><world><model name="wall"><static>true</static><pose>0.05 0.05 0 0 0 0</pose>
        <link><collision><geometry><box><size>0.08 0.08 1</size></box></geometry></collision>
        </link></model></world></sdf>""")
    original = path.read_bytes()
    pgm = folder / 'world.pgm'
    Image.new('L', (2, 2), 254).save(pgm)
    with pytest.raises(ValueError, match='PGM and SDF disagree'):
        prepare_map(folder)
    assert path.read_bytes() == original
    Image.fromarray(np.array([[254, 254], [0, 254]], dtype=np.uint8)).save(pgm)
    source = pgm.read_bytes()
    prepare_map(folder)
    assert (folder / 'world.source.yaml').read_bytes() == original
    assert pgm.read_bytes() == source
    spec = yaml.safe_load(path.read_text())
    assert spec['resolution'] == .025 and spec['origin'] == [0., 0., 0.]
    with Image.open(folder / spec['image']) as image:
        assert image.size == (8, 8)
        assert image.getpixel((0, 7)) == 0 and image.getpixel((0, 3)) == 254


@pytest.mark.parametrize('xy,yaw', [(.1, .12), (.08, .1)])
def test_runtime_tolerances_match_snapshot(tmp_path, xy, yaw):
    from metrics import verify_goal_checker
    import yaml
    checker = dict(xy_goal_tolerance=xy, yaw_goal_tolerance=yaw)
    config = dict(controller_server=dict(ros__parameters=dict(general_goal_checker=checker)))
    (tmp_path / 'config').mkdir()
    (tmp_path / 'config/nav2_params.yaml').write_text(yaml.safe_dump(config))
    runtime = {'general_goal_checker.' + k: v for k, v in checker.items()}
    verify_goal_checker(tmp_path, runtime)
    for key in runtime:
        with pytest.raises(ValueError, match='Unexpected runtime goal tolerance'):
            verify_goal_checker(tmp_path, {**runtime, key: .2})


def test_amcl_error_uses_only_interpolated_ground_truth():
    from metrics import amcl_error
    truth = np.array([[0., 1., 3.], [1., 2., 4.]])
    estimates = np.array([[-1., -2., 3.], [.5, 1.53, 3.54], [2., 0., 1.]])
    assert amcl_error(truth, estimates) == pytest.approx(5.)
    assert amcl_error(truth, estimates[[0, 2]]) is None


@pytest.mark.parametrize('auto_pose', [False, True])
def test_initial_pose_order_matches_frozen_config(tmp_path, monkeypatch, auto_pose):
    from unittest.mock import Mock
    import benchmark
    import yaml
    params = {'amcl': {'ros__parameters': {'set_initial_pose': auto_pose}}}
    (tmp_path / 'config').mkdir()
    (tmp_path / 'config/nav2_params.yaml').write_text(yaml.safe_dump(params))
    calls = []

    def launch(args, **kwargs):
        calls.append([str(arg) for arg in args])
        process = Mock()
        process.wait.return_value = process.poll.return_value = 0
        return process

    monkeypatch.setattr(benchmark.sp, 'Popen', launch)
    job = dict(world='open', mode='dwb', seed=42, start=[.1, .2])
    benchmark.run_trial(tmp_path, tmp_path, job, 84)
    nav = next(args for args in calls if 'controller:=dwb' in args)
    assert 'set_initial_pose:=' + str(auto_pose).lower() in nav
    init = [i for i, args in enumerate(calls) if 'initialize_amcl.py' in args]
    ready = next(i for i, args in enumerate(calls) if '--startup' in args)
    if auto_pose:
        assert len(init) == 1 and init[0] > ready and '--initialize' not in calls[ready]
    else:
        assert not init and calls[ready][-2:] == ['--initialize', str(tmp_path / 'init.log')]
    assert any(arg.endswith('probe.py') for arg in calls[-1])


@pytest.mark.parametrize('responds', [True, False])
def test_amcl_service_preflight_retries_only_read_only_calls(monkeypatch, responds):
    from unittest.mock import Mock
    import lifecycle
    node = Mock()
    client = node.create_client.return_value
    client.srv_name = '/amcl/get_state'
    client.wait_for_service.return_value = True
    pending = Mock()
    pending.done.side_effect = [False, True] if responds else [False] * 3
    client.call_async.return_value = pending
    monkeypatch.setattr(lifecycle.rclpy, 'spin_until_future_complete', Mock())
    if responds:
        lifecycle.wait_for_amcl_service(node)
        assert client.call_async.call_count == 2
    else:
        with pytest.raises(TimeoutError, match='amcl/get_state'):
            lifecycle.wait_for_amcl_service(node)
        assert client.call_async.call_count == 3
    node.destroy_client.assert_called_once_with(client)


def test_gazebo_shutdown_targets_trial_and_handles_timeout(tmp_path, monkeypatch):
    from unittest.mock import Mock
    import benchmark
    service = Mock(side_effect=benchmark.sp.TimeoutExpired('gz', 5))
    monkeypatch.setattr(benchmark.sp, 'run', service)
    benchmark.pause_gazebo({}, tmp_path)
    service.assert_not_called()
    env = {'GZ_PARTITION': 'lpc_123_456'}
    benchmark.pause_gazebo(env, tmp_path)
    assert service.call_args.kwargs['env'] == env
    args = service.call_args.args[0]
    assert '/world/aplus/control' in args and 'pause: true' in args
    assert 'timed out' in (tmp_path / 'pause.log').read_text()


def test_gazebo_pause_waits_for_confirmed_stats(tmp_path, monkeypatch):
    from unittest.mock import Mock
    import benchmark
    service = Mock(side_effect=[Mock(), Mock(stdout='paused: true\n'),
                                Mock(stdout='paused: true\npaused: true\n')])
    monkeypatch.setattr(benchmark.sp, 'run', service)
    benchmark.pause_gazebo({'GZ_PARTITION': 'lpc_123_456'}, tmp_path)
    assert service.call_count == 3
    assert '/world/aplus/stats' in service.call_args.args[0]
    assert 'World paused' in (tmp_path / 'pause.log').read_text()


def test_english_report_keeps_failed_trials_and_separates_partial_results(tmp_path):
    rows = [dict(route='r1', repeat=1, world='open', mode=mode, outcome='success',
                 goal_m=.04, yaw_rad=.07, misses=0, shutdown_warning=False, elapsed=12.5)
            for mode in ('dwb', 'mppi', 'rpp')]
    rows.append(dict(rows[0], route='r2', outcome='timeout', elapsed=30))
    write_markdown(tmp_path, 'pilot', rows, [], 27, [])
    text = (tmp_path / 'REPORT.md').read_text()
    assert '3/4 recorded trials passed' in text
    assert '4 of 27 scheduled trials' in text
    assert '| DWB | 1/2 | 50.0% | 1/2 | 0 | 1 | 0 |' in text
    assert '| DWB | 12.50 |' in text
    assert 'paired.csv' not in text
    assert text.replace('³', '').replace('°', '').replace('·', '').isascii()


def test_amcl_yaw_wrap_and_legacy_samples():
    from metrics import amcl_yaw_error
    truth = np.array([[0, 0, 0, np.deg2rad(179)], [1, 0, 0, np.deg2rad(-179)]])
    estimates = np.array([[.5, 0, 0, np.deg2rad(-179)]])
    assert amcl_yaw_error(truth, estimates) == pytest.approx(1.)
    assert amcl_yaw_error(truth, estimates[:, :3]) is None
