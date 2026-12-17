#!/usr/bin/env python3
"""Validate recorded Stage C episode bundles and aggregate their metrics."""

from __future__ import annotations

import argparse
from contextlib import nullcontext
from pathlib import Path
import sys


REPOSITORY_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPOSITORY_ROOT / "ai" / "src"))

from robot_aplus_rl.benchmark_result_ingestion import (  # noqa: E402
    IngestionError,
    ingest_navigation_runs,
    write_ingestion_outputs,
)
from robot_aplus_rl.navigation_benchmark_plan import CONFIGS  # noqa: E402


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_directories", nargs="*", type=Path,
                        help="complete episode evidence directories")
    parser.add_argument("--archive-root", type=Path,
                        help="directory of .tar.xz archives for attempts without retained raw directories")
    parser.add_argument("--workspace-root", type=Path, default=REPOSITORY_ROOT)
    parser.add_argument(
        "--scenario-manifest", type=Path,
        default=REPOSITORY_ROOT / CONFIGS["scenario_manifest"],
    )
    parser.add_argument(
        "--policy-manifest", type=Path,
        default=REPOSITORY_ROOT / CONFIGS["policy_manifest"],
    )
    parser.add_argument(
        "--protocol", type=Path,
        default=REPOSITORY_ROOT / CONFIGS["protocol"],
    )
    parser.add_argument(
        "--runtime-contract", type=Path,
        default=REPOSITORY_ROOT / CONFIGS["runtime_contract"],
    )
    parser.add_argument("--split", required=True, choices=("validation", "held_out_test"))
    parser.add_argument("--benchmark-plan", type=Path,
                        help="required immutable plan for complete held-out coverage")
    parser.add_argument("--revalidate-existing-held-out-run", action="store_true",
                        help="offline evidence replay: use the run's frozen source identity instead of requiring today's source checkout")
    parser.add_argument("--ledger-backed-partial", action="store_true",
                        help="report actual attempts and validated bundles for a stopped held-out campaign")
    parser.add_argument("--output-dir", type=Path, required=True,
                        help="new output directory outside all source run directories")
    return parser


def main() -> int:
    args = build_parser().parse_args()
    try:
        source_paths = args.run_directories
        runs = nullcontext(source_paths)
        if args.archive_root is not None:
            if source_paths or args.split != "held_out_test" or args.benchmark_plan is None:
                raise IngestionError("archive input requires held-out split and a benchmark plan, without raw input paths")
            from robot_aplus_rl.benchmark_archive_ingestion import archived_runs

            source_paths = [args.archive_root, args.benchmark_plan.resolve().parent / "attempts"]
            runs = archived_runs(args.workspace_root, args.benchmark_plan, args.archive_root,
                                 ledger_backed_partial=args.ledger_backed_partial)
        elif not source_paths and not args.ledger_backed_partial:
            raise IngestionError("at least one run directory or --archive-root is required")
        with runs as input_runs:
            result = ingest_navigation_runs(
                input_runs,
                workspace_root=args.workspace_root,
                scenario_manifest=args.scenario_manifest,
                policy_manifest=args.policy_manifest,
                protocol=args.protocol,
                runtime_contract=args.runtime_contract,
                expected_split=args.split,
                benchmark_plan_path=args.benchmark_plan,
                require_complete_coverage=(not args.ledger_backed_partial and
                                           (args.archive_root is not None or
                                            (args.split == "held_out_test"
                                             and not args.revalidate_existing_held_out_run))),
                allow_historical_source_for_revalidation=args.revalidate_existing_held_out_run,
                ledger_backed_partial=args.ledger_backed_partial,
            )
        if args.ledger_backed_partial:
            source_paths = [*source_paths, args.benchmark_plan.resolve().parent / "attempts",
                            args.benchmark_plan.resolve().parent / "launcher_logs"]
        write_ingestion_outputs(result, args.output_dir, source_paths)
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
