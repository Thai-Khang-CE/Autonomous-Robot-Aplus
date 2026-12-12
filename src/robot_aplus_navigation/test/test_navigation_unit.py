"""Fast unit/config regression tests executed by colcon test."""
from pathlib import Path
import yaml

PKG_ROOT = Path(__file__).resolve().parents[1]


def test_nav2_params_core_safety():
    params = yaml.safe_load((PKG_ROOT / 'config' / 'nav2_params.yaml').read_text())
    assert params['amcl']['ros__parameters']['set_initial_pose'] is True
    assert params['velocity_smoother']['ros__parameters']['feedback'] == 'OPEN_LOOP'
    cm = params['collision_monitor']['ros__parameters']
    assert 'PolygonStop' in cm['polygons']
    assert cm['PolygonStop']['action_type'] == 'stop'
