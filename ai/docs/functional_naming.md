# Functional naming guide

Canonical names describe responsibility rather than a development week or project stage. The milestone labels A/B1b/C0–C4 remain in project history and acceptance discussions; they are not the preferred implementation names.

## Runtime modules

| Previous name | Canonical module |
|---|---|
| `stage_c_benchmark_plan` | `navigation_benchmark_plan` |
| `stage_c_benchmark_ledger` | `navigation_benchmark_ledger` |
| `stage_c_episode` | `navigation_episode` |
| `stage_c_localization_contract` | `localization_feedback_contract` |
| `stage_c_localization_refresh` | `localization_feedback_refresh` |
| `stage_c_readiness` | `navigation_readiness` |
| `stage_c_result_ingestion` | `benchmark_result_ingestion` |
| `stage_c_source_identity` | `runtime_source_identity` |

## Commands

| Previous command | Canonical command |
|---|---|
| `ai/scripts/audit_week9.py` | `ai/scripts/audit_historical_experiments.py` |
| `ai/scripts/week10.py` | `ai/scripts/experiment_protocol.py` |
| `ai/scripts/evaluate_week10.py` | `ai/scripts/evaluate_frozen_policies.py` |
| `ai/scripts/plot_week10.py` | `ai/scripts/plot_experiment_results.py` |
| `ai/scripts/report_week10_tables.py` | `ai/scripts/generate_experiment_tables.py` |
| `ai/scripts/verify_week10.py` | `ai/scripts/verify_experiment_evidence.py` |
| `ai/scripts/ingest_stage_c_results.py` | `ai/scripts/ingest_navigation_results.py` |
| `ai/scripts/generate_stage_c_nav2_params.py` | `ai/scripts/generate_nav2_parameters.py` |
| `ai/scripts/verify_stage_c_navigation_prearm.py` | `ai/scripts/verify_navigation_safety.py` |
| `ai/scripts/verify_stage_c_world_readiness.py` | `ai/scripts/verify_simulation_readiness.py` |
| `ai/scripts/stage_c_failure_evidence.py` | `ai/scripts/navigation_failure_evidence.py` |
| `ai/scripts/prepare_stage_c_benchmark.py` | `ai/scripts/prepare_navigation_benchmark.py` |
| `ai/scripts/run_stage_c_benchmark.py` | `ai/scripts/run_navigation_benchmark.py` |
| `ai/scripts/generate_stage_c_scenarios.py` | `ai/scripts/generate_navigation_scenarios.py` |

## Configuration, launch and generated worlds

| Previous location | Canonical location |
|---|---|
| `ai/configs/stage_c` | `ai/configs/navigation_benchmark` |
| `ai/docs/stage_c_protocol` | `ai/docs/navigation_protocol` |
| `src/robot_aplus_simulation/worlds/stage_c_generated` | `src/robot_aplus_simulation/worlds/navigation_scenarios` |
| `src/robot_aplus_simulation/worlds/stage_c_generated_unique_v2` | `src/robot_aplus_simulation/worlds/navigation_scenarios_unique_v2` |
| `src/robot_aplus_simulation/worlds/stage_c_generated_unique_v3` | `src/robot_aplus_simulation/worlds/navigation_scenarios_unique_v3` |
| `stage_c_nav2.launch.py` | `navigation_stack.launch.py` |
| `ai/requirements-week10.txt` | `ai/requirements-experiments.txt` |

## Documentation and tests

Current reports use functional filenames, including `policy_integration_gate_status.md`, `navigation_benchmark_checklist.md`, `navigation_protocol/`, `navigation_results_analysis_2026-12-09.md` and `simulation_release_assessment_2026-12-09.md`. Test filenames follow the corresponding responsibility. The complete mapping is recorded in `ai/evidence/functional_naming_migration_20261209/naming_plan.json`.

## Compatibility and evidence

- Legacy Python module/command adapters forward to the canonical implementation. They do not implement a second supervisor, policy, benchmark or safety check.
- Old document/configuration/launch/world locations are relative symlinks. They preserve historical command reproduction and links. New work uses the canonical locations.
- Frozen manifests, maps, worlds, raw measurements, historical recorded source and checkpoint contents retain their original bytes. A path inside an old manifest is provenance; it is not rewritten just to make the old receipt appear current.
- ROS topics/services, Gazebo contact topics, recorded event/phase/schema identifiers and hash-domain labels retain their established wire spelling. Renaming those would be a separate compatibility change. Public helper aliases remain available to historical verification scripts.
- Configuration-reference validation accepts a relative alias only when it resolves to the exact supplied file inside the workspace. Identical content at another path, traversal, absolute references and outside-workspace symlinks do not establish authorization.
- Safety thresholds, command ownership, explicit arming and observation/action contracts are unchanged.

## Verification and experiment boundary

The source tree has a new content identity. Existing frozen benchmark plans must not be resumed as though no source change occurred. Earlier motion results remain evidence for their recorded source fingerprint. A new freeze and the applicable checks are required before subsequent benchmark execution.

No simulation movement is needed to rename files. Regression, import/command compatibility, build/install, symlink target, configuration identity and immutable-evidence checks are recorded separately; earlier failed checks are retained.
