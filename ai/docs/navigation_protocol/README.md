# Stage C-SIM working protocol

**Decision update 2026-12-07:** The user asked to select the working numbers and continue Stage C-SIM through completion. The experiment_protocol.yaml records that user-authorized, Gazebo-only scope, conditional on each applicable safety gate passing. Physical hardware remains out of scope. The external/formal capstone acceptance specification remains unverified.

## Known status

- B1b has a limited technical PASS for the isolated fixture and bounded motion windows recorded in [the completion review](../policy_integration_completion_review.md). That does not claim goal completion or Stage C acceptance.
- Stage C-SIM motion benchmark has not started; only protocol/preparation work is recorded so far.
- The working values and Gazebo-only scope were selected by the user; the external official acceptance specification and approval source remain unverified.
- Gazebo-only Stage C execution is authorized by the current user instruction, subject to the existing safety gates; physical hardware is not authorized.

## Draft artifacts

- [`metric_definitions.md`](metric_definitions.md) documents candidate episode denominators and metric calculations.
- [`experiment_protocol.template.yaml`](../../configs/stage_c/experiment_protocol.template.yaml) leaves unapproved values unset and explicitly disables motion.
- [`scenario_manifest.template.yaml`](../../configs/stage_c/scenario_manifest.template.yaml) is an empty, unfrozen schema starter.
- [`stage_c_checklist.md`](../navigation_benchmark_checklist.md) tracks preparation and later approval gates.

Before each motion run, verify the configured safety gates, command ownership, fresh current-epoch data, explicit arm, independent abort, and stop acceptance. The selected protocol does not recover an external acceptance specification or waive any safety gate.


## Manifest QA update 2026-12-07

The initial generated manifest is retained as historical evidence. Static QA found repeated test-world geometries before any tuning or held-out episode. The current working protocol now points to scenario_manifest.unique_v3.yaml, with 10 distinct world hashes per test category, 10 goal pairs per world, and package-share-relative file paths accepted by the launch allowlist. Its freeze receipt and route/hash/SDF/installed-path checks are in ai/evidence/stage_c_finalization_20261207_01/. v1 and v2 remain preserved with supersession receipts. This is still a working protocol; formal capstone acceptance remains unverified and motion remains blocked by the current simulator freshness/stall gate.
