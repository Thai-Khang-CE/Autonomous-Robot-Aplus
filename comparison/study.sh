#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source comparison/env.sh
study=ai/evidence/matched-sac-mppi
plan=$study/benchmark_plan.json
config=(--protocol comparison/experiment_protocol.yaml --scenario-manifest comparison/manifest.yaml
        --policy-manifest comparison/policy_manifest.yaml --runtime-contract comparison/runtime_contract.yaml)
case "$1" in
  bind) python comparison/bind.py ;;
  validate)
    method=$2
    scenario=$3
    [[ "$scenario" =~ ^(open-validation-00-00|indoor-validation-02-08|narrow-validation-01-08)$ ]] || exit 2
    case "$method" in
      sac) opts=(--algorithm sac --checkpoint comparison/models/sac.zip
          --expected-sha256 9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54
          --amcl-goal-assistance-enabled --policy-goal-approach-tolerance-m 0.15
          --validation-dds-profile-sha256 bc07a4424e3bcbf9283346e1344d8c93d40044a07d3cc86f52d206c3ff027abc) ;;
      mppi) opts=(--navigation-method nav2 --retain-nav2-behavior-plugins) ;;
      *) exit 2 ;;
    esac
    mkdir -p ai/evidence
    out=$(mktemp -d "ai/evidence/validation-$method-$scenario.XXXXXX")
    cp comparison/mppi.yaml "$out/params.yaml"
    echo "$out"
    flock -n ai/evidence/.navigation-benchmark-runtime.lock python ai/scripts/verify_navigation_safety.py \
      --manifest comparison/manifest.yaml --scenario-id "$scenario" --output "$out/run" \
      --nav2-params comparison/mppi.yaml --qualification-scan-hz 30 --software-render-threads 2 \
      --benchmark-navigation --navigation-episode --nav2-composed --episode-timeout-sim-s 120 \
      --policy-max-linear-mps 0.07 --policy-max-angular-radps 0.15 "${opts[@]}" ;;
  freeze)
    python ai/scripts/prepare_navigation_benchmark.py "${config[@]}" --output-dir "$study" \
      --watchdog-plugin "$(ros2 pkg prefix robot_aplus_simulation)/lib/libcommand_watchdog.so" \
      --nav2-params comparison/mppi.yaml --freeze-verification comparison/routes.json ;;
  preview) python ai/scripts/run_navigation_benchmark.py --plan "$plan" --dry-run ;;
  run) python ai/scripts/run_navigation_benchmark.py --plan "$plan" --confirm-held-out-motion \
       --archive-passed-attempts --archive-xz-preset 1 --min-evidence-free-bytes 8589934592 \
       --evidence-backing-volume "${BACKING_VOLUME:-/mnt/c}" ;;
  analyze) python ai/scripts/ingest_navigation_results.py "${config[@]}" --benchmark-plan "$plan" \
       --archive-root "$study/attempt_archives" --split held_out_test --output-dir "$study/analysis" ;;
  *) echo 'Use bind, validate <sac|mppi> <validation-id>, freeze, preview, run or analyze'; exit 2 ;;
esac
