from pathlib import Path
import sys


REPOSITORY_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = REPOSITORY_ROOT / "ai" / "scripts"
sys.path.insert(0, str(REPOSITORY_ROOT / "ai" / "src"))
sys.path.insert(0, str(SCRIPTS))

from robot_aplus_rl.navigation_benchmark_plan import CONFIGS
import ingest_navigation_results


def test_result_ingestion_defaults_match_the_frozen_runtime_plan() -> None:
    args = ingest_navigation_results.build_parser().parse_args([
        "run-directory", "--split", "validation", "--output-dir", "output",
    ])

    assert args.scenario_manifest == REPOSITORY_ROOT / CONFIGS["scenario_manifest"]
    assert args.policy_manifest == REPOSITORY_ROOT / CONFIGS["policy_manifest"]
    assert args.protocol == REPOSITORY_ROOT / CONFIGS["protocol"]
    assert args.runtime_contract == REPOSITORY_ROOT / CONFIGS["runtime_contract"]
