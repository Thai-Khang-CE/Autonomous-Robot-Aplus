#!/usr/bin/env python3
"""Validate recorded Stage C episode bundles and aggregate their metrics."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys


REPOSITORY_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPOSITORY_ROOT / "ai" / "src"))

from robot_aplus_rl.benchmark_result_ingestion import (  # noqa: E402
    IngestionError,
    ingest_navigation_runs,
    write_ingestion_outputs,
)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_directories", nargs="+", type=Path,
                        help="complete episode evidence directories")
    parser.add_argument("--workspace-root", type=Path, default=REPOSITORY_ROOT)
    parser.add_argument(
        "--scenario-manifest", type=Path,
        default=REPOSITORY_ROOT / "ai/configs/navigation_benchmark/scenario_manifest.runtime_v4.yaml",
    )
    parser.add_argument(
        "--policy-manifest", type=Path,
        default=REPOSITORY_ROOT / "ai/configs/navigation_benchmark/policy_manifest.runtime_v4.yaml",
    )
    parser.add_argument(
        "--protocol", type=Path,
        default=REPOSITORY_ROOT / "ai/configs/navigation_benchmark/experiment_protocol.yaml",
    )
    parser.add_argument(
        "--runtime-contract", type=Path,
        default=REPOSITORY_ROOT / "ai/configs/navigation_benchmark/runtime_contract.v4.yaml",
    )
    parser.add_argument("--split", required=True, choices=("validation", "held_out_test"))
    parser.add_argument("--benchmark-plan", type=Path,
                        help="required immutable plan for complete held-out coverage")
    parser.add_argument("--revalidate-existing-held-out-run", action="store_true",
                        help="offline evidence replay: use the run's frozen source identity instead of requiring today's source checkout")
    parser.add_argument("--output-dir", type=Path, required=True,
                        help="new output directory outside all source run directories")
    return parser


def main() -> int:
    args = build_parser().parse_args()
    try:
        result = ingest_navigation_runs(
            args.run_directories,
            workspace_root=args.workspace_root,
            scenario_manifest=args.scenario_manifest,
            policy_manifest=args.policy_manifest,
            protocol=args.protocol,
            runtime_contract=args.runtime_contract,
            expected_split=args.split,
            benchmark_plan_path=args.benchmark_plan,
            require_complete_coverage=(args.split == "held_out_test"
                                       and not args.revalidate_existing_held_out_run),
            allow_historical_source_for_revalidation=args.revalidate_existing_held_out_run,
        )
        write_ingestion_outputs(result, args.output_dir, args.run_directories)
    except (IngestionError, OSError, ValueError) as exc:
        print(f"Stage C evidence rejected: {exc}", file=sys.stderr)
        return 2
    print(
        f"Validated {len(result['episode_rows'])} episode(s); outputs: "
        f"{args.output_dir.resolve()}"
    )
    print("Protocol status: working_protocol_unratified")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
