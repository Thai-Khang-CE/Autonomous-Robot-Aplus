# B75–B80: SAC Motion Qualification

## Final status — B1b is not complete

The SAC controlled run **FAILed** after zero-only 10/10 and the arc-stop test PASSed: the worker produced 11 nonzero candidates, but all 454 `/cmd_vel` samples were zero; odometry/Gazebo recorded no movement. The goal was not reached. The supervisor and worker both exited with a RuntimeError at
`rclpy.executors._take_subscription`; the traceback did not identify which subscription. All policy motion stopped after the failure; PPO, SAC retry, longer navigation, and benchmark are **NOT RUN**. B1b is **BLOCKED**.

The checkpoint SHA-256 was directly verified as `9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54`, matching the run configuration, execution manifest, and checkpoint manifest. One incorrect 40-character value in the summary was corrected; see `../evidence/b1b_motion_gate_2026-12-06/checkpoint_digest_reconciliation.json`. The raw SAC trace was not modified.

Stage C has no official checklist/task IDs/acceptance criteria in the source currently available, handoffs reviewed, or fetched remote documents. Stage C is **BLOCKED for lack of scope; NOT RUN**. Do not infer requirements from Nav2 plans or Week 11.

## Assessment before the zero-only batch and SAC run (historical; superseded by results below)

## Decision from the earlier preflight

**Stop at Gate 1. SAC motion NOT RUN.** A new zero-only preflight with the trace clock added failed before arm: the supervisor exited with a `RuntimeError` in `rclpy.executors._take_subscription`; the unique `/cmd_vel` publisher check did not pass. Because this is a mandatory gate, do not rerun preflight, start the SAC worker, or issue SAC nonzero candidates.

The historical checkpoint `/mnt/c/Users/Viet.Nguyen.Van/projects/robot-aplus-week9-rl/results/sac/extended_seed0/final_model.zip` has 3,116,698 bytes, SHA-256 `9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54`, matching the prior manifest. It was only read/hashed; it was not loaded into a worker during that turn. See `../evidence/sac_motion_qualification/checkpoint_manifest.json`.

## Sequence of the earlier preflight before SAC was permitted

1. Checked branch `feat/gazebo-policy-adapter` at `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`, clean working tree at start, AGENTS.md, supervisor, worker, Gazebo watchdog/launch, B69–B74, and stop limits. Watchdog 300ms; `STOP_TIME=0.85` s unchanged.
2. `policy_preflight` zero-only PASS: ROS `/clock` and Gazebo `/world/aplus/clock` each had one publisher, 360 scan rays, one `/cmd_vel` owner, one Gazebo-path publisher; the watchdog received the correlated stop service.
3. `stop_preflight` zero-only PASS: front scan 1.100067m vs geometry 1.100042m, maximum error 0.005791m; independent emergency-stop service worked.
4. `arc_stop` PASS with candidate 0.02m/s + 0.04rad/s in an isolated fixture. This was the required short stop test using current code before SAC. Supervisor still owned the final path; arm log confirmed epoch 0, `clock_publishers=1`, `clock_pending=False`, inputs/TF present, downstream `zero_only`.
5. Before SAC, the harness was adjusted to calculate the control window from supervisor arm, with a planned stop trigger at 0.60s and independent process abort at 0.70s; raw ROS/Gazebo clock, epoch checks, supervisor/inputs/launch fingerprints were added. **The new logic had not yet been tested in SAC motion.**
6. `policy_preflight_updated` zero-only FAIL. `verify_policy_navigation.py:293` did not find exactly one `/cmd_vel` owner; supervisor log ended with `RuntimeError: Unable to convert call argument '0' to Python object` in `rclpy.executors._take_subscription`. Watchdog log: `awaiting_command → zero_only → expired` with `wheel_targets_zero=true` throughout. Gazebo log recorded `command_age_ms=300.678`, `paused=0`. No `arm_transition`, no worker log; all 65 pose samples had x=y=yaw=0. The endpoint list was not recorded at the assertion, so an empty owner set could not be distinguished from another abnormal graph state; the supervisor crash is directly observed.

Each run used a separate ROS_DOMAIN_ID/GZ_PARTITION: 211/212/213/214, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, OGRE2 headless, `QT_QPA_PLATFORM=offscreen`, `LIBGL_ALWAYS_SOFTWARE=1`. Actual commands are in the logs and examples:

```bash
timeout -k 12s 110s python ai/scripts/verify_policy_navigation.py --phase preflight --output PATH
timeout -k 12s 60s python ai/scripts/qualify_gazebo_stop.py --phase preflight --output PATH
timeout -k 12s 65s python ai/scripts/qualify_gazebo_stop.py --phase arc_emergency_stop --preflight PATH/approved_fixture.json --output PATH
```

Use Python from `/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/bin/python`, source ROS Jazzy and the two package installs; PYTHONPATH includes `ai/src:ai/scripts`. The SAC command `--algorithm sac --phase bounded_navigation` **was not run**. There are no SAC action results, SAC trajectory, SAC goal distance, or SAC success rate to report.


## SAC controlled-motion verification after zero-only 10/10 — 2026-12-06

**FAIL — stop at the first SAC run; PPO and every subsequent attempt NOT RUN.** Prearm 10/10 and one short moving-stop arc had just PASSed, so one SAC policy test was run in the isolated fixture. The checkpoint was not modified; hash `9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54` matched the manifest. Window set to 0.60s (hard cap <0.80s), external process abort 0.70s, limits 0.02m/s and 0.04rad/s, watchdog 300ms, stop criterion 0.85s.

The worker emitted 11 nonzero candidates (linear 0.01116–0.02m/s, angular 0.04rad/s), but final `/cmd_vel` had 0 nonzero among 454 rows. Supervisor log recorded `stale_feedback`, `missing_command`, `stale_command`; there is insufficient evidence to assign all rejection to one cause. Odometry max |v| was `5.16e-14 m/s`, Gazebo pose displacement 0m, zero nonzero wheel-target rows. Initial goal distance 0.8m; the goal was **not reached**. The harness stopped because `first_motion is not None` was not met; stop latency from motion could not be measured.

Stop event `sac-bounded_navigation-6213`: trigger monotonic 29856.331019448s; downstream receipt 29856.333377s; supervisor detected 29856.337347028s; zero published 29856.341170302s. Watchdog held `wheel_targets_zero=true`; the stop event path was handled, but this is not SAC moving-stop proof because the robot never moved. Policy window through trigger was 0.60584s, within the cap.

Both supervisor and worker exited with `RuntimeError: Unable to convert call argument '0' to Python object` in `rclpy.executors._take_subscription`. The traceback did not name the subscription/topic; root cause remains **UNRESOLVED**. Worker stderr also showed an OpenCV extension built with NumPy 1.x being imported with NumPy 2.5.4 and producing an ABI warning/error, although the worker continued initialization, entered arm state, and emitted candidates. The effect of the ABI warning on cadence/inference is unproven. ROS was not patched, the exception was not caught/ignored, and environment dependencies were not changed in this turn.

Raw evidence: `../evidence/b1b_motion_gate_2026-12-06/sac_08s_run1/` (commands, checkpoint hash, `worker.log`, `supervisor.log`, `watchdog.log`, candidates/final commands, odometry/Gazebo pose, clock, endpoints, lifecycle, external abort). Preliminary manual hash mismatch was rejected before ROS launch and preserved separately at `../evidence/b1b_motion_gate_2026-12-06/sac_08s/precheck_failure.txt`; it caused no motion and is not this SAC run.


## Offline consistency review after the SAC run — no simulator restarted

Compare raw CSVs, stop trigger, supervisor/worker logs, and source timestamp semantics:

- `candidates.csv`: 23 observed messages, 11 with nonzero velocity. One nonzero candidate was received by the recorder before arm; the supervisor arm path clears old candidates before permitting policy commands. Three nonzero candidates were received during the arm-to-stop window (0.6058395s); seven nonzero candidates reached the recorder after stop. This is timestamp-window analysis, not exact ID correlation. The worker continued producing candidates after stop, but supervisor final output remained zero due to the safety stop/latch.
- All 23 values of
  `receipt_wall - created_wall` were in the range 6.182–96.564ms. `created_wall` is the monotonic timestamp recorded by the worker before inference;
  `receipt_wall` is the recorder's monotonic timestamp. This interval includes inference time and ROS delivery; they cannot be separated as transport latency.
- `accepted_commands.csv`: 454 records, no nonzero `/cmd_vel`. `odometry.csv` and `gazebo_pose.csv` show no movement; the goal was not reached.
- The supervisor logs only changes in reasons `stale_feedback`, `missing_command`, `stale_command`, then `downstream_stop`; this is not a decision record for each candidate and does not prove why any individual candidate was rejected. Therefore, the cause of the missing final command remains **UNRESOLVED**.
- Both tracebacks end in generic
  `rclpy.executors._take_subscription`; the message does not identify the topic/subscription. The NumPy/OpenCV ABI warning appears in worker startup, but there is no evidence it caused the executor error or caused the action to be dropped.

### Independent review checklist P0–P5

- **P0 CSV integrity — PASS:** 8 CSVs (candidate, final command, observation, odometry, Gazebo pose, scan health, ROS clock, Gazebo clock) contain 33,266 rows total; no missing/truncated rows, numeric NaN/Inf cells, or duplicate/backward receipt timestamps in files with wall timestamps. CSVs without a sequence column are explicitly marked as impossible to sequence-match.
- **P1 candidate→final reconciliation — BLOCKED:** count/window analysis is in `offline_sac_evidence_audit.json`; no unique ID exists between TwistStamped candidates and final Twist, so no fabricated per-message table was made.
- **P2 supervisor rejection — PARTIAL:** logs record transitions `stale_feedback`, `missing_command`, `stale_command`, `downstream_stop`; they are not records for each candidate. Exact rejection reason for each command is unknown.
- **P3 exception timeline — BLOCKED:** the raw traceback reports `_take_subscription`, but has no topic/subscription attribution or monotonic timestamp for the exception itself. Process lifecycle and log ordering are preserved in raw evidence; they do not locate the exception precisely relative to each candidate.
- **P4 command path — PARTIAL:** candidate recorder and final ROS `/cmd_vel` recorder worked; final commands were only zero. For this SAC run there is no per-message bridge receive/forward trace and Gazebo watchdog lease-refresh event that can be matched to a candidate.
- **P5 pure-function replay — NOT RUN:** exact supervisor callback-time SafetyFeedback (sensor/TF/goal stamps) and command decision records are unavailable. Replay using the nearest observation would invent assumptions about timing/candidate and would not be a valid run replay. ROS, Gazebo, or policy were not run during this audit.

Offline conclusion: raw records are consistent with **candidate generation but fail-closed final-command rejection/no motion**. There is no evidence of goal-directed movement. There is no per-message ID to link an individual candidate to a supervisor decision. Offline diagnosis with fixtures/mocks that include topic-callback attribution is needed before reconsidering the motion gate; SAC/PPO were not rerun in this turn.


## Addendum — bounded SAC motion requalification (2026-12-08)

The previous no-motion SAC run remains **FAIL**. A new isolated run with the persistent native Gazebo arm client demonstrated bounded SAC-driven motion and stopping: two nonzero current-window candidates produced three supervisor-owned final commands, with 0.733 mm Gazebo displacement and +0.003315 rad yaw. Stop was confirmed in 8.823 ms by Gazebo pose and 145.215 ms by odometry, under the unchanged 0.85 s limit. Goal distance increased slightly and the goal was not reached. The old 62-character checkpoint digest was rejected before simulation; direct file hashing yielded the 64-character digest recorded in the new evidence without changing the historical manifest. See [detailed addendum](b1b_bounded_policy_motion_qualification_2026-12-08.md) and raw artifacts under `../evidence/estop_probe_diagnosis_20261208_01/`. Historical watchdog/publish/rclpy causes remain unresolved; longer navigation and Stage C motion remain not run/not authorized.
