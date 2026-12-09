from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest


LAUNCH_FILE = Path(__file__).resolve().parents[2] / "src/robot_aplus_simulation/launch/simulation.launch.py"
SPEC = importlib.util.spec_from_file_location("robot_aplus_simulation_launch", LAUNCH_FILE)
assert SPEC is not None and SPEC.loader is not None
launch_module = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(launch_module)


def test_benchmark_mode_allows_30_hz_in_generated_held_out_world():
    world = "stage_c_generated_unique_v3/open_held_out_test_00"
    assert launch_module._is_generated_world(world)
    launch_module.validate_scan_cadence(
        "30", benchmark_navigation=True, is_generated_world=True
    )


def test_benchmark_mode_allows_30_hz_in_generated_validation_world():
    world = "stage_c_generated_unique_v3/open_validation_00"
    assert launch_module._is_generated_world(world)
    launch_module.validate_scan_cadence(
        "30", benchmark_navigation=True, is_generated_world=True
    )


@pytest.mark.parametrize(
    ("scan_hz", "benchmark_navigation", "is_generated_world"),
    [
        ("30", False, True),
        ("30", True, False),
        ("40", True, True),
    ],
)
def test_alternate_scan_cadence_remains_restricted(
    scan_hz, benchmark_navigation, is_generated_world
):
    with pytest.raises(ValueError, match="isolated generated Stage C benchmark world"):
        launch_module.validate_scan_cadence(
            scan_hz,
            benchmark_navigation=benchmark_navigation,
            is_generated_world=is_generated_world,
        )


def test_default_scan_cadence_remains_available_for_non_benchmark_worlds():
    launch_module.validate_scan_cadence(
        "20", benchmark_navigation=False, is_generated_world=False
    )
