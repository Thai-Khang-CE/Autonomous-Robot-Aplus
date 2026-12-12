"""Fast unit/config regression tests executed by colcon test."""
import importlib.util
from pathlib import Path

import pytest
import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction

PKG_ROOT = Path(__file__).resolve().parents[1]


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
