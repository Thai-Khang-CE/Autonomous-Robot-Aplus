# Functional naming verification — 2026-12-09

## Change

The current implementation uses names based on responsibility across runtime modules, command-line scripts, tests, configuration, launch, generated worlds and documentation. The complete mapping is in [the naming guide](functional_naming.md) and `ai/evidence/functional_naming_migration_20261209/naming_plan.json`.

The migration moves 68 individual files and 5 directories. It names 8 runtime modules, 14 scripts, 15 test files and 29 current documents explicitly. Existing paths remain thin import/command adapters or relative symlinks where historical reproduction requires them. There is one canonical implementation per component.

Examples:

- `robot_aplus_rl.navigation_episode`
- `robot_aplus_rl.navigation_benchmark_plan`
- `robot_aplus_rl.localization_feedback_contract`
- `ai/scripts/verify_navigation_safety.py`
- `ai/scripts/run_navigation_benchmark.py`
- `ai/configs/navigation_benchmark/`
- `navigation_stack.launch.py`
- `ai/docs/simulation_release_assessment_2026-12-09.md`

## Verification outcomes

| Check | Result |
|---|---|
| Initial regression after mechanical reference update | FAIL; 20 failed, 804 passed. Synthetic fixture used the old directory while its references used the new one; a world-path expectation also used the old resolved name. Logs retained |
| Corrected full regression | PASS; 831 tests, 3 warnings, 44.33 s |
| First build using an old install tree | FAIL; CMake could not replace an existing directory with a compatibility symlink. No environment/evidence was deleted |
| Fresh isolated build/install | PASS; both ROS packages, exit 0, about 2 min 10 s |
| Python compilation and complete diff whitespace check | PASS; exit 0 |
| Legacy/canonical import identity | PASS; 22 module objects and 4 public helper aliases point to identical implementations |
| Canonical command help | PASS; 6 safe argparse entrypoints, exit 0 |
| Installed launch/world compatibility | PASS; functional launch exists and 3 old world directory aliases resolve to their canonical installed directories |
| Original evidence and vendor source | PASS; 2289 recorded files unchanged |
| Frozen configurations and worlds | PASS; 368 files retain their original bytes |
| Gazebo motion using renamed tree | NOT RUN in this naming verification |

Seven added provenance cases verify configuration alias handling: an old relative path resolving to the exact frozen file is accepted; a different file with identical bytes, an outside-workspace symlink, traversal, an absolute reference, an empty value and a missing value are rejected. Frozen SHA checks remain active. This is needed because resolving a directory alias changes its canonical pathname.

The existing command supervisor, ROS supervisor and worker numeric constants are unchanged; the native watchdog source is byte-identical. Topic/service/event/schema identifiers and hash-domain labels remain stable. Watchdog 300 ms and stop acceptance 0.85 s are unchanged.

## Environment and limits

Existing Python environment: `/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv`; ROS Jazzy; Gazebo Harmonic. No dependencies or environments were installed or recreated.

The fresh verification overlay is `/home/nvviet05/robot_aplus_ws/verification_artifacts/functional_naming_verification_20261209/install/`. The earlier install tree remains preserved; do not treat its initial partial install as the qualified renamed overlay.

The optional system OpenCV/NumPy ABI warning and Matplotlib 3D warning remain visible in alias-import diagnostics. Import checks and the tested 2D suite completed successfully; no blanket claim of every optional package's ABI compatibility is made.

This is a source naming change with a new runtime fingerprint. Existing frozen benchmark plans cannot be resumed under it without a new freeze and applicable runtime verification. Historical PASS/FAIL/UNRESOLVED records and raw paths remain unchanged. C4 release remains NO-GO.
