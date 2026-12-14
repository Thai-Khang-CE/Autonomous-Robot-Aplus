# Nav2 — Stale Timestamp and Teardown Environment Diagnosis, 2026-12-09

## Current results

**New evidence; benchmark gate remains BLOCKED.** Gazebo was not launched, no actuator command was issued, and the held-out entry was not rerun.

Two separate issues were examined: (1) velocity-smoother header timestamps; (2) runtime omission of a previously validated lifecycle overlay. They are not combined into one root cause.

## Timestamp — installed-node verification

Installed `ros-jazzy-nav2-velocity-smoother` and `ros-jazzy-nav2-collision-monitor` are both version 1.3.14. Runtime params set `stamp_smoothed_velocity_with_smoothing_time: false`, `velocity_timeout: 0.3`.

Compared against upstream tag 1.3.14:
- The velocity smoother copies the source header stamp to output when the option above is false. The output timestamp is selected before the velocity-timeout branch.
- The collision monitor forwards the input header to output.
- Therefore, multiple smoothed outputs retaining the same source timestamp are supported by the source; they are not evidence that the bridge lost messages.

Reference sources, downloaded under `upstream/` for comparison:
- https://raw.githubusercontent.com/ros-navigation/navigation2/1.3.14/nav2_velocity_smoother/src/velocity_smoother.cpp
- https://raw.githubusercontent.com/ros-navigation/navigation2/1.3.14/nav2_collision_monitor/src/collision_monitor_node.cpp

The new fixture launched the installed velocity-smoother executable, ROS domain 231, zero TwistStamped only, separate `/diagnostic/zero_input` and `/diagnostic/zero_output`, and its own simulation clock. No Gazebo or supervisor/actuator was running. Configure/activate and deactivate/cleanup were called explicitly.

**PASS:** all 6 zero outputs retained the input stamp; maximum source age at the observer was 278.797921 ms; process exit 0. The fixture confirms stamp-retention behavior and zero-only operation. Adding a hypothetical 100 ms delivery delay to the last output is explicitly marked as a calculation, not a measured delay or a reproduction of the old run's root cause. No claim is made to have measured exact source-emission-to-receipt timing for the old raw run.

The failed Nav2 run had angular sequence 0.12, 0.09, 0.06, 0.03, 0.0; stamp 100.588 s was retained in subsequent outputs. The final zero command reached the adapter at sim time 100.904 s, source age 316 ms. The adapter correctly rejected it under contract. The raw run did not capture per-stage controller/smoother/collision-monitor input/output, so the 316 ms has not been located among source age, timer emission, and delivery. There is no evidence to justify changing the stamp to receipt time, renewing freshness automatically, or bypassing the stale zero.

This is a contract mismatch to address through reviewed stop/freshness design; do not enable stamp rewriting or ignore stale data to continue the benchmark.

## Teardown — reproduction of missing overlay

Records from 12/07 verified two distinct teardown defects: lifecycle callback lifetime (upstream Jazzy backport) and behavior-library lifetime. The recent runner retained behavior libraries, but its command environment sourced only Jazzy, bridge, and Robot Aplus overlay; it did not source the lifecycle overlay.

Reconstructing that overlay list resolves `nav2_lifecycle_manager` to `/opt/ros/jazzy`. Since process maps for Nav2 PID 943 from the old run do not exist, no claim is made that library mapping was directly measured in that lost process.

The original `run_lifecycle_repro.py` / `lifecycle_repro.launch.py` fixture was reused as-is; it contains only smoother server and lifecycle manager, no activation, no velocity commands:
- **Stock package:** lifecycle fixture loaded successfully; SIGINT was sent to launch owner; component container PID 501 exited **-11**. Launcher script exit 0 is not interpreted as PASS; the child log is the teardown result.
- **Patched overlay:** same fixture with existing lifecycle overlay sourced, domain 230; container PID 552 **exited cleanly with 0**, with no process group member left alive.
- This A/B confirms the stock package still has the known failure mode and the overlay remains effective. It does not prove all -11 failures in the full Nav2 stack have the same cause.

Hash library:
- Stock: `55b2b7fa283f485175051db108bbd4f1ad7c176659c6e2c348bdcc7d2439b68b`.
- Patched: `39b0542cdfa64494a324b8d3d572767cc3983fad1442da0c1df255c4cbfc16a5`, matches the 12/07 receipt.
- Reused overlay: `/home/nvviet05/robot_aplus_ws/verification_artifacts/stage_c_nav2_lifecycle_fix_20261207_01/install/local_setup.bash`.

One fixture attempt with domain 233 could not initialize DDS because FastDDS computed a port above its limit; `patched_lifecycle.log` is retained as tooling FAIL. Domain 230 was a non-actuator diagnostic fixture, not a retry of a motion safety test.

Two initial setup attempts did not reach the ROS fixture: ROS Python package metadata was missing, then gymnasium was missing because system Python was used without adding the existing venv. The runtime path was corrected to reuse the venv; no package was installed. These setup errors are not counted as runtime outcomes.

`repo/core` is currently the 12/07 ros_gz_bridge dump; it is not used to explain the 12/09 Nav2 -11.

## Evidence and commands

All new raw artifacts are in `ai/evidence/nav2_stale_stamp_diagnosis_20261209/`:
- `zero_smoother_fixture.py`, `events.jsonl`, `summary.json`, `smoother_process.log`.
- `stock_lifecycle.log`, `stock_lifecycle.cleanup.json`, `baseline_lifecycle_prefix_current.txt`.
- `patched_lifecycle_domain230.log`, `patched_lifecycle_domain230.cleanup.json`, `patched_lifecycle_prefix.txt`.
- `patched_lifecycle.log` (domain 233 setup FAIL).
- `upstream/` reference source.

Smoother fixture: source `/opt/ros/jazzy/setup.bash`, run `timeout 35s /usr/bin/python3 ai/evidence/nav2_stale_stamp_diagnosis_20261209/zero_smoother_fixture.py`; exit 0.

Lifecycle fixture command: `timeout 30s /usr/bin/python3 ai/evidence/stage_c_orderly_shutdown_20261207_01/run_lifecycle_repro.py OUTPUT true`, sourcing Jazzy + bridge + Robot Aplus overlay. The patched branch also sources the lifecycle overlay. PYTHONPATH includes repo ai/scripts, ai/src, venv site-packages, ROS site-packages, and /usr/lib/python3/dist-packages.

## Next decision

- **PASS:** zero-only installed smoother header-preservation fixture; isolated lifecycle overlay teardown.
- **FAIL:** stock lifecycle fixture teardown -11; domain 233 fixture startup.
- **BLOCKED:** the full Nav2 stale-command mechanism and latest full-stack teardown have not been verified.
- **NOT RUN:** full Gazebo requalification, new held-out entry, training/tuning, or motion.

Pin and verify dependency overlays before launch (resolved package/library path + hash, not only source filename). Add a zero-only fixture for the smoother → collision monitor → adapter chain with input/output receipt traces to distinguish stale output caused by timer, transport, or upstream update cessation. Do not change freshness 300 ms, watchdog 300 ms, or stop 0.85 s.

C4 remains NO-GO. There is one verified lifecycle configuration for environment recovery; there is no basis to resume the benchmark.


## Addendum — zero-only chain, dependency guard, and full stack

### Component-chain evidence

Run `zero_chain_fixture_v2.py` with installed smoother/collision-monitor executables, a synthetic 5 m scan, and a static stop zone. Diagnostic topics are separate; no actuator is present. The adapter guard uses the production `nav2_command_rejection_reason` function.

- `chain_direct_v2/summary.json`: **PASS**, 6 accepted, 0 stale rejected, max source age **287.544704 ms**.
- `chain_injected_100ms/summary.json`: **PASS fault injection**, 4 accepted, 2 stale rejected, maximum source age **389.218826 ms**, with 100 ms deliberately injected. This is a created failure for contract testing, not evidence that the old run had real delay.
- Both nodes exited with code 0 in both fixtures. Only zeros were published. No exact per-message matching is claimed.
- The first fixture `chain_direct/` FAILed startup because an empty YAML array has no ROS parameter type. Its log is retained. v2 uses valid scan and circle configuration. A syntax error while creating v2 was corrected before v2 execution; it is not counted as a ROS runtime outcome.

Conclusion: retaining the source stamp through the pipeline is observed behavior; the adapter rejects outputs older than 300 ms as required by contract. There is no evidence to relax freshness or automatically replace an old command's stamp.

### Runtime dependency gap correction

Added `ai/src/robot_aplus_rl/nav2_runtime_dependencies.py`, a requirements YAML, and a guard in the benchmark runner before ledger creation/process launch. The child probe loads the library by SONAME and reads `/proc/self/maps`, checking the package prefix and verified SHA-256. The probe creates no ROS node and has no actuator.

The correction preserves thresholds and command semantics; no system package was installed or patched. Future `attempt_started` traces will record resolved dependency identity. Dry-run is only a preview and is not treated as proof of runtime readiness.

- `runtime_stock_rejection.json`: **REJECTED**, expected stock SHA-256.
- `runtime_overlay_acceptance.json`: **PASS**, expected patched SHA-256 and actual loader mapping.
- Tests check an incorrect hash, prefix/mapping mismatch, probe error, and runner rejection before ledger/process creation.
- The guard currently lives in the benchmark runner; a direct verifier caller must call the same guard before launch, as the new validation script does. No claim is made that the standalone verifier checked dependencies on its own.

Source/config have changed: plan v9 no longer matches current source; do not resume/retry that plan. A new source freeze and provenance review are required before benchmarking.

### Gazebo full-stack zero-only

`run_full_zero.sh` sources the bridge + current Robot Aplus build + lifecycle overlay, calls the dependency guard, then runs the verifier for 15 s zero-only on **open-validation-00-00**. No navigation episode, policy worker, or navigation goal is involved.

`nav2_full_zero/result.json`: **PASS**:
- Supervisor and watchdog were explicitly armed; epoch 0; fresh post-arm inputs.
- 429 final command samples, **0 nonzero**; wheel targets remained zero.
- **0 watchdog expirations**, max observed watchdog status source age **76.864 ms**.
- Ground-truth position/yaw drift **0**.
- One ROS final publisher (`command_safety_supervisor`), one command-bridge subscriber; identity snapshots are in the result.
- No navigation goal and no Nav2 candidate was created (`nav2_command_input_count=0`).
- Explicit stop event `stagec-zero-prearm-1908`.
- Container PID 2156 **exited 0**; no live simulation/supervisor/Nav2 cleanup member remained.
- `stop_metrics=null`: zero-only testing does not measure moving-stop latency.

This verifies full-stack startup/arm/zero/teardown after environment recovery; it does not verify stale commands during navigation or authorize opening the motion gate.

### New-source regression

- Full pytest after sourcing the correct Robot Aplus overlay: **760 passed, 3 warnings**, exit 0, 45.30 s. `retry_01_pytest.log`, `retry_01_pytest.xml`, `retry_01_pytest.exit`.
- The initial run had **755 passed, 5 failed** because the missing Robot Aplus overlay prevented Xacro from finding the package description. Preserve `pytest.log` / `pytest.xml` / `pytest.exit=1`; no tests or production code were altered to bypass this.
- Both ROS packages build **PASS**, summary says 2 packages finished; `colcon_build.log`. Shell file `colcon_build.exit` is empty due to launcher variable passing; do not use it as exit-code evidence. Tool completion and build summary were checked; the missing status-file detail is retained.
- compileall and tracked diff-check **PASS**, exit 0 in `retry_01_compileall.exit` and `retry_01_diff_check.exit`.
- Historical `core` remains the 12/07 ros_gz_bridge dump, 151900160 bytes; it is not used as Nav2 crash evidence.

**C2 motion gate remains BLOCKED because command freshness has not been fully localized.** Failed episodes were not changed to PASS; no further benchmark/motion was run. C4 remains NO-GO; one environment correction is verified and a source guard prevents accidental reuse of the wrong lifecycle package.
