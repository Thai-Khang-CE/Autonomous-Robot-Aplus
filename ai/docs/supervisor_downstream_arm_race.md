# B1b: fixing the race between supervisor arm and the downstream watchdog

**Date:** 2026-12-07
**Branch / HEAD:** feat/gazebo-policy-adapter / 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158
**Decision:** The cause of the SAC pre-arm failure has been identified and a supervisor fix is available; integration verification of the new change is **BLOCKED**, because the E-stop service check stops before arm. No policy or motion rerun.

## Confirmed cause

In evidence stage_c_sac_policy_smoke_20261207_01, the arm sequence allowed the supervisor to forward candidates before the downstream watchdog acknowledged the leased state:

| Event | CLOCK_MONOTONIC | Evidence |
|---|---:|---|
| Supervisor accepted arm while downstream was still zero_only | 168357.669998 s | supervisor.jsonl, arm_transition accepted=true |
| Gazebo arm service called | 168357.686625 s | gazebo_service_calls.jsonl |
| Supervisor decided to publish a nonzero candidate while downstream was still zero_only | 168357.857355 s | supervisor.jsonl, output_linear=0.00593748, output_angular=0.02968742 |
| ROS observer recorded a nonzero final command | 168357.857896 s | final_commands.csv |
| Watchdog received a command within the same interval | 168357.857872 s | watchdog.jsonl, same WSL boot ID |
| Supervisor observed downstream transition to invalid_command | 168357.861521 s | supervisor.jsonl |
| Downstream arm service returned failure | 168358.081239 s | gazebo_service_calls.jsonl, empty response, success=false |

The observer/receiver timestamps are approximately 24 µs apart, with the same CLOCK_MONOTONIC and boot ID. Twist has no unique ID, so this is a temporal correlation, not an exact per-message match. The causal conclusion is strengthened by the state transition immediately afterward and the C++ OnCommand() branch: an unarmed watchdog latches invalid_command when it receives a nonzero command; OnArm() only accepts a zero command, no latch, and a fresh lease. The arm service was therefore rejected. This is the cause of the SAC pre-arm failure above; it does not prove or retrospectively explain historical watchdog failures.

## Fail-closed change

In ai/src/robot_aplus_rl/ros_command_supervisor.py:

- Supervisor arm only initializes the state waiting for downstream acknowledgement.
- While waiting, all policy candidates are dropped; the supervisor timer continues sending zero.
- New candidates are enabled only after downstream status newer than the arm request, with leased, wheel_targets_zero=true, status matching downstream boot, PID and epoch, a fresh source timestamp within the supervisor epoch, and a still-matching process start identity.
- Candidates arriving before acknowledgement are not retained for reuse.
- Invalid/malformed status, PID/epoch changes, stale status or unsafe wheel state cause supervisor disarm and zero publication.
- The pre-arm gate also requires zero_only status, zero wheels, a live process and status with valid boot/epoch/PID/source timestamp.

No changes to the command message, QoS, watchdog timeout 300 ms, stop threshold 0.85 s, velocity/acceleration limits or watchdog logic. No auto-arm.

New regression coverage in ai/tests/test_ros_command_routes.py covers candidates blocked before lease acknowledgement, gate opening after fresh leased zero status, nonzero wheel targets, epoch changes, invalid boot/PID/status metadata or a nonexistent process.

## Verification

| Check | Result | Evidence |
|---|---|---|
| Focused supervisor/route tests | **PASS, exit 0** | ../evidence/arm_race_remediation_20261207_01/pytest_focused_final.log |
| Full pytest suite | **PASS, 350 tests, exit 0** | ../evidence/arm_race_remediation_20261207_01/pytest_full_final.log |
| ROS build | **PASS, 2 packages, exit 0** | ../evidence/arm_race_remediation_20261207_01/colcon_build_final.log |
| compileall | **PASS, exit 0** | ../evidence/arm_race_remediation_20261207_01/verification_summary.json |
| py_compile of the two modified files | **PASS, exit 0** | ../evidence/arm_race_remediation_20261207_01/verification_summary.json |
| git diff --check | **PASS, exit 0** | ../evidence/arm_race_remediation_20261207_01/verification_summary.json |

Environment: Ubuntu 24.04 WSL2, ROS 2 Jazzy, Gazebo Harmonic 8.15.0, Python 3.12.3, rmw_fastrtps_cpp, boot ID ea28c212-0d30-44cc-b9fd-3ed571f00fdf.

### Zero-only integration after the fix

A new zero_only_prearm verifier run stopped **before arm** at RuntimeError("downstream abort service is missing or already latched"). Watchdog status remained zero_only, wheel_targets_zero=true; there were 1 ROS clock publisher, 101 scan, 242 odom, 336 TF and 279 watchdog-status samples. There were 84 watchdog receives and 84 lease refreshes. All 11 recorded final commands were zero; no row had nonzero wheel targets; ground-truth pose remained stationary and maximum odometry drift was 1.53e-15 m. No supervisor arm, downstream arm or policy motion occurred.

This run confirms startup and zero-only command flow, but **did not pass the E-stop service check and could not test the new arm handshake**. The verifier currently does not separately record the probe's transport_ok/response pair; therefore service discovery/transport timeout cannot yet be distinguished from an already-latched response. This error must not be considered fixed or its cause guessed.

Raw evidence, without overwriting the failed run:

- SAC failure due to the arm race: ../evidence/stage_c_sac_policy_smoke_20261207_01/
- Zero-only run stopped before arm: ../evidence/arm_race_remediation_20261207_01/zero_only_prearm/
- Verification summary and Git snapshot: ../evidence/arm_race_remediation_20261207_01/verification_summary.json

## Gate decision

- **PASS:** The specific root cause of the SAC arm race was reconstructed; supervisor change and offline regression.
- **FAIL:** New zero-only integration stopped at the E-stop service probe; insufficient evidence to confirm the new arm handshake runs on the real supervisor/watchdog.
- **BLOCKED:** The B1b motion gate remains closed. No SAC/PPO motion, navigation, benchmark or Stage C motion.
- **NOT RUN:** SAC retry after the fix, PPO, goal completion, duration extension and benchmark.

The historical watchdog 304.510 ms, publish 318.592 ms and rclpy RuntimeError remain **UNRESOLVED**. No commit, push, merge or changes to main. The 300 ms and 0.85 s thresholds remain unchanged.

## Update 2026-12-08 — native E-stop probe and candidate boundary

The native read-only readiness probe passed a fixture with a subscription and Gazebo zero-only integration; explicit arm/lease acknowledgement was observed. A candidate created before ack but arriving after ack was reproduced with a FAIL regression and fixed; 370 tests PASS. Three zero-only sessions with different objectives PASS, with no motion. Historical timing errors remain UNRESOLVED, B1b motion acceptance is not complete. Details and raw evidence: [estop_probe_recovery.md](estop_probe_recovery.md).
