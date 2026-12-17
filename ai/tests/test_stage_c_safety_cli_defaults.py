from pathlib import Path
import sys

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("gz.transport13")

REPOSITORY_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = REPOSITORY_ROOT / "ai" / "scripts"
sys.path.insert(0, str(REPOSITORY_ROOT / "ai" / "src"))
sys.path.insert(0, str(SCRIPTS))

from robot_aplus_rl.navigation_benchmark_plan import CONFIGS
from verify_navigation_safety import (
    DEFAULT_EXPERIMENT_PROTOCOL_PATH,
    DEFAULT_NAV2_PARAMS_PATH,
    DEFAULT_SCENARIO_MANIFEST_PATH,
    build_parser,
)


def test_navigation_safety_defaults_match_the_frozen_runtime_plan() -> None:
    args = build_parser().parse_args(["--scenario-id", "fixture", "--output", "out"])

    assert DEFAULT_EXPERIMENT_PROTOCOL_PATH == REPOSITORY_ROOT / CONFIGS["protocol"]
    assert DEFAULT_SCENARIO_MANIFEST_PATH == REPOSITORY_ROOT / CONFIGS["scenario_manifest"]
    assert DEFAULT_NAV2_PARAMS_PATH == REPOSITORY_ROOT / CONFIGS["nav2_params"]
    assert args.manifest == DEFAULT_SCENARIO_MANIFEST_PATH
    assert args.nav2_params == DEFAULT_NAV2_PARAMS_PATH
