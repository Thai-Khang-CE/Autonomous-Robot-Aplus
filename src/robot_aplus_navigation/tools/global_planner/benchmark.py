#!/usr/bin/env python3
"""Run both Gazebo/NavFn experiments or reproduce the reports from a recorded dataset."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import os
import shutil
import subprocess
import sys
from zipfile import ZipFile, ZIP_DEFLATED

from prepare_scenarios import prepare
from analyze_results import analyze_results
from audit import read
from verify_report import verify

HERE = Path(__file__).resolve().parent


def collect(root, build, source, args):
    """Keep the NavFn counter overlay local to the second batch of workers."""

    def worker(index):
        cmd = [
            sys.executable,
            "-u",
            HERE / "collect_worlds.py",
            root,
            source,
            index,
            args.jobs,
            args.runs,
            args.warmup,
            args.domain_id,
            build,
        ]
        if source == "expanded_nodes":
            cmd = [
                "bash",
                "-ec",
                'source "$1"; shift; exec "$@"',
                "gpl",
                build / "install/local_setup.bash",
                *cmd,
            ]
        log = root / "logs" / source / f"worker_{index}.log"
        with log.open("w") as stream:
            result = subprocess.run(list(map(str, cmd)), stdout=stream, stderr=subprocess.STDOUT)
        if result.returncode:
            raise RuntimeError(f"{source} worker {index} failed. See {log}")

    print("Collecting", source, flush=True)
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        list(pool.map(worker, range(args.jobs)))


def package(root):
    files = [
        root / "captions.txt",
        root / "report.html",
        *sorted((root / "metrics").glob("*.csv")),
        *sorted((root / "figures").rglob("*")),
    ]
    path = root / "thesis_figures_01_08.zip"
    with ZipFile(path, "x", compression=ZIP_DEFLATED) as archive:
        for file in files:
            if file.is_file():
                archive.write(file, file.relative_to(root))
    with ZipFile(path) as archive:
        if archive.testzip() is not None:
            raise RuntimeError("Archive validation failed")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--worlds", type=Path, help="Directory of v3 SDF, PGM and map YAML files")
    group.add_argument(
        "--replay", type=Path, help="Read inputs and raw measurements from a previous run"
    )
    parser.add_argument("--output", type=Path, required=True, help="New or empty result directory")
    parser.add_argument("--pairs", type=int, default=10)
    parser.add_argument("--runs", type=int, default=30)
    parser.add_argument("--warmup", type=int, default=1)
    parser.add_argument("--jobs", type=int, default=3)
    parser.add_argument(
        "--domain-id", type=int, default=60, help="First of consecutive domains, one per world"
    )
    args = parser.parse_args()
    if not __debug__:
        parser.error("The benchmark requires assertions. Disable Python optimization.")
    if min(args.pairs, args.jobs, args.runs) < 1 or args.warmup < 0:
        parser.error("Use positive pairs, jobs and runs, and non-negative warmup")
    source = (args.worlds or args.replay).resolve()
    root = args.output.resolve()
    if not source.is_dir() or root.is_relative_to(source):
        parser.error("Provide an existing source directory and a separate output location")
    if root.exists() and (not root.is_dir() or any(root.iterdir())):
        parser.error("Output must be new or empty. Existing measurements are protected.")
    if args.replay:
        for name in ["worlds.csv", "inputs", "raw/baseline", "raw/expanded_nodes"]:
            if not (source / name).exists():
                parser.error(f"Missing {name} in {source}")
    os.environ.update(
        ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
        OPENBLAS_NUM_THREADS="1",
        OMP_NUM_THREADS="1",
        LP_NUM_THREADS="3",
    )
    root.mkdir(parents=True, exist_ok=True)
    for name in ["baseline", "expanded_nodes"]:
        (root / "logs" / name).mkdir(parents=True)
    if args.replay:
        for name in ["inputs", "raw"]:
            shutil.copytree(source / name, root / name)
        shutil.copyfile(source / "worlds.csv", root / "worlds.csv")
    else:
        prepare(root, source, args.pairs)
        size = len(read(root / "worlds.csv"))
        if args.domain_id < 1 or args.domain_id + size - 1 > 101:
            parser.error("Select a domain range within 1..101 for these worlds")
        args.jobs = min(size, args.jobs)
    build = Path.cwd() / "build/gpl_benchmark"
    mode = "replay" if args.replay else "live"
    with (root / "logs/expanded_nodes/build.log").open("w") as log:
        subprocess.run(
            ["bash", HERE / "expanded_nodes/build.sh", build, mode],
            check=True,
            stdout=log,
            stderr=subprocess.STDOUT,
        )
    if not args.replay:
        shutil.copyfile(build / "counter.diff", root / "logs/expanded_nodes/counter.diff")
        for source_name in ("baseline", "expanded_nodes"):
            collect(root, build, source_name, args)
    analyze_results(root, build / "replay")
    subprocess.run(
        [
            sys.executable,
            HERE / "plot_global_planner.py",
            "--input",
            root,
            "--jobs",
            str(args.jobs),
        ],
        check=True,
    )
    verify(root)
    package(root)
    print("Verified report:", root / "report.html")


if __name__ == "__main__":
    main()
