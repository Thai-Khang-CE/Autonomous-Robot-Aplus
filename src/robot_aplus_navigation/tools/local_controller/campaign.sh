#!/bin/bash
# Sequential, resumable campaign from the workspace root.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
tools=$(realpath "$(dirname "$0")")
root=$(realpath -m "${1:-Evaluation_LPC}")
mkdir -p "$root"
exec 9>"$root/campaign.lock"
flock -n 9 || exit 1
for phase in pilot official; do
    python3 -u "$tools/benchmark.py" "$phase" --root "$root" >> "$root/$phase.log" 2>&1
    python3 "$tools/report.py" "$phase" --root "$root" | tee "$root/$phase-audit.log"
    python3 "$tools/figures.py" "$phase" --root "$root"
done
