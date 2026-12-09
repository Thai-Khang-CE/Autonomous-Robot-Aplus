# Stage C episode evidence ingestion

`ai/scripts/ingest_stage_c_results.py` is an offline validator and metrics adapter. It reads one complete `result.json` evidence bundle per attempted scenario, rejects incomplete or inconsistent provenance, calls the existing `aggregate_episodes` implementation, and writes outputs to a new directory. It does not launch Gazebo, issue ROS commands, alter source evidence, or tune a policy.

The accepted protocol remains `working_protocol_unratified`; this tool does not establish that the draft thresholds are formally approved.

## Usage

Use the frozen Stage C configuration files by default and select the expected split explicitly:

```bash
python ai/scripts/ingest_stage_c_results.py \
  /path/to/run_a /path/to/run_b \
  --split held_out_test \
  --output-dir /path/to/new_metrics_directory
```

The output directory must not already exist and must be separate from every input bundle. The tool validates all input runs before creating the output directory. It writes:

- `episode_metrics.csv` — one normalized row per attempted scenario, including infrastructure failures.
- `aggregate_metrics.json` — the existing policy/category aggregate, with valid navigation and infrastructure-failure denominators kept separate.
- `validation_receipt.json` — per-run evidence SHA-256 values, checkpoint/world/manifest identity, stop measurements, epoch/process IDs, and frozen configuration hashes.

An invalid bundle returns a CLI error and produces no output directory.

## Validation performed

- Scenario ID, split, scenario-manifest SHA-256, world SHA-256, and current world-file contents must match the runtime manifest.
- PPO/SAC checkpoint path and on-disk SHA-256 must match the policy manifest. Recorded qualification caps must agree with the policy, runtime contract, and protocol.
- A completed episode needs explicit supervisor and watchdog arm evidence, one `/cmd_vel` supervisor publisher, one bridge subscriber, current-boot process identities, complete watchdog/supervisor/worker traces, and an empty cleanup process group.
- Required raw evidence includes final commands, Gazebo pose, odometry, scan, TF, clock, readiness, watchdog status, contact events, worker candidates (for PPO/SAC), and trace summaries. Source evidence hashes are retained in the receipt.
- CSV wall-time series must be finite and ordered. Sensor/TF/clock samples must overlap the armed window. Watchdog and worker traces must use the recorded boot identity; Gazebo samples and terminal events must use the armed epoch.
- The final downstream watchdog snapshot must be after the terminal stop, identify the current boot/epoch/process, and show zero wheel targets. Final commands must respect the frozen action caps and no nonzero final output may occur after the terminal event.
- A collision requires recorded unexpected contact; a success requires the frozen goal tolerance, explicit goal completion and stopped goal hold; a timeout must match the scenario's simulation-time deadline. Measured stopping must remain within the runtime contract.
- An infrastructure failure is preserved as an attempted run but excluded from the navigation denominator by the existing aggregator. It needs a structured failure event, a matching `failure_event.json`, and `launch.log`; it does not require a worker trace when failure occurred before worker startup.
- Worker candidate trace and CSV candidate counts are compared for completeness. The current command interface has no unique per-message identifier, so the adapter does not claim one-to-one payload correlation.

## Current configuration gate

The repository's current uncommitted Stage C snapshot is not internally consistent for benchmark ingestion. `policy_manifest.runtime_v4.yaml` and `experiment_protocol.yaml` specify common caps of `0.07 m/s` and `0.15 rad/s`, while `runtime_contract.v4.yaml` records the currently qualified caps as `0.02 m/s` and `0.04 rad/s`. The adapter deliberately rejects this configuration instead of selecting or rewriting a value. This must be resolved in the runtime/protocol freeze before real evidence can be ingested.

The available December 8 pilot evidence is not treated as held-out benchmark evidence. The protocol excludes pilot runs from validation/test metrics, and the current cap mismatch blocks the default CLI before run ingestion. No existing run was modified or reclassified by this adapter.

## Verification scope and limits

Synthetic tests exercise success, collision, timeout, safety abort, infrastructure failure, missing/stale evidence, duplicate policy/scenario IDs, output isolation, cap mismatch, and action-limit rejection. These are validator tests only; they do not verify Gazebo, ROS transport, navigation performance, or the formal acceptance specification. No benchmark episode was run by this implementation.
