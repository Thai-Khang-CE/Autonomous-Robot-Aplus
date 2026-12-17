"""Verify explicit, simulator-local renderer selection without loading a driver."""
import ast
from pathlib import Path

import pytest

SOURCE = Path(__file__).resolve().parents[2] / 'src/robot_aplus_simulation/launch/simulation.launch.py'
tree = ast.parse(SOURCE.read_text())
node = next(x for x in tree.body if isinstance(x, ast.FunctionDef) and x.name == 'make_simulator_environment')
namespace = {'Path': Path}
exec(compile(ast.Module(body=[node], type_ignores=[]), str(SOURCE), 'exec'), namespace)
make_environment = namespace['make_simulator_environment']


@pytest.fixture
def installed_driver(monkeypatch, tmp_path):
    library = tmp_path / 'librender_driver_keepalive.so'
    library.write_bytes(b'fixture helper; never loaded')
    original = Path.is_file
    monkeypatch.setattr(Path, 'is_file', lambda path: path == Path('/usr/lib/wsl/lib/libd3d12core.so') or original(path))
    return tmp_path


def test_default_preserves_existing_environment_without_mutation(tmp_path):
    original = {'LIBGL_ALWAYS_SOFTWARE': '1', 'GALLIUM_DRIVER': 'llvmpipe', 'OTHER': 'kept'}
    actual = make_environment(original, tmp_path, 'auto', 'Intel')
    assert actual == original
    assert actual is not original


def test_hardware_selection_is_explicit_and_does_not_change_parent_or_ros_environment(installed_driver):
    original = {'LIBGL_ALWAYS_SOFTWARE': '1', 'ROS_DOMAIN_ID': '124', 'LD_PRELOAD': '/diagnostics/trace.so'}
    before = dict(original)
    actual = make_environment(original, installed_driver, 'wsl_d3d12', 'Intel')
    assert original == before
    assert 'LIBGL_ALWAYS_SOFTWARE' not in actual
    assert actual['GALLIUM_DRIVER'] == 'd3d12'
    assert actual['MESA_D3D12_DEFAULT_ADAPTER_NAME'] == 'Intel'
    assert actual['ROBOT_APLUS_D3D12_KEEPALIVE'] == '1'
    assert actual['ROS_DOMAIN_ID'] == '124'
    assert actual['LD_PRELOAD'].split() == ['/diagnostics/trace.so', str(installed_driver / 'librender_driver_keepalive.so')]


@pytest.mark.parametrize('separator', [' ', ':'])
def test_existing_diagnostic_preload_and_keepalive_are_not_duplicated(installed_driver, separator):
    path = str(installed_driver / 'librender_driver_keepalive.so')
    original = {'LD_PRELOAD': '/trace.so' + separator + path}
    assert make_environment(original, installed_driver, 'wsl_d3d12', 'Intel')['LD_PRELOAD'] == original['LD_PRELOAD']


def test_missing_helper_rejects_candidate_without_falling_back(installed_driver):
    (installed_driver / 'librender_driver_keepalive.so').unlink()
    with pytest.raises(ValueError, match='driver and installed keepalive'):
        make_environment({}, installed_driver, 'wsl_d3d12', 'Intel')


def test_missing_driver_rejects_candidate_without_falling_back(tmp_path, monkeypatch):
    (tmp_path / 'librender_driver_keepalive.so').write_bytes(b'fixture')
    original = Path.is_file
    monkeypatch.setattr(Path, 'is_file', lambda path: False if path == Path('/usr/lib/wsl/lib/libd3d12core.so') else original(path))
    with pytest.raises(ValueError, match='driver and installed keepalive'):
        make_environment({}, tmp_path, 'wsl_d3d12', 'Intel')


@pytest.mark.parametrize('adapter', ['', ' ', '\nIntel', 'Intel\0', 'Intel\r'])
def test_invalid_adapter_rejects_candidate(installed_driver, adapter):
    with pytest.raises(ValueError, match='adapter name'):
        make_environment({}, installed_driver, 'wsl_d3d12', adapter)


def test_unknown_backend_is_not_silently_accepted(tmp_path):
    with pytest.raises(ValueError, match='unsupported rendering backend'):
        make_environment({}, tmp_path, 'unknown', 'Intel')


def test_software_worker_cap_changes_only_owned_simulator_copy(tmp_path):
    original = {'LP_NUM_THREADS': '8', 'GALLIUM_DRIVER': 'llvmpipe', 'ROS_DOMAIN_ID': '124'}
    expected_parent = dict(original)
    actual = make_environment(original, tmp_path, 'auto', 'Intel', 2)
    assert original == expected_parent
    assert actual == {**original, 'LP_NUM_THREADS': '2'}
    assert 'LD_PRELOAD' not in actual


@pytest.mark.parametrize('threads', [-1, 1, 3, True, 2.0, '2'])
def test_unmeasured_or_malformed_worker_caps_are_rejected(tmp_path, threads):
    with pytest.raises(ValueError, match='software renderer threads'):
        make_environment({}, tmp_path, 'auto', 'Intel', threads)


@pytest.mark.parametrize('environment, backend', [
    ({}, 'wsl_d3d12'),
    ({'GALLIUM_DRIVER': 'd3d12'}, 'auto'),
    ({'ROBOT_APLUS_D3D12_KEEPALIVE': '1'}, 'auto'),
])
def test_worker_cap_rejects_conflicting_hardware_selection(tmp_path, environment, backend):
    with pytest.raises(ValueError, match='hardware renderer'):
        make_environment(environment, tmp_path, backend, 'Intel', 2)
