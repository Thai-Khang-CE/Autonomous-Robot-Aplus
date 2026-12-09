# Simulation terminal command-window verification

Date: 2026-12-09. Stage C remains in progress; C4 is NO-GO. A NO-GO report does not complete the benchmark.

## Evidence for the new cause

The original FAIL remains under:
`ai/evidence/nav2_timeout_boundary_qualification_20261209/validation_episode120/`.
The native watchdog episode_timeout occurred at monotonic 83175328081649 ns; the supervisor actually called nonzero publish at 83175328698864 ns, 617215 ns later. Both traces share CLOCK_MONOTONIC and boot ID. This is a real late publication, not merely a late observer receipt. Downstream had latched zero and did not refresh the lease after timeout. Native fail-closed protection worked; the requirement for no nonzero publication after the terminal event still FAILS.

The cause of this event is that the supervisor reacts to native terminal status through an asynchronous path, leaving a delay before receipt. This is separate from, and does not retroactively explain, the historical 304.510 ms command age, 318.592 ms publish or RuntimeError; those causes remain UNRESOLVED.

## Minimal correction and scope

- Keep native timeout 120000000000 ns, watchdog 300 ms wall and stop acceptance 0.85 s wall unchanged.
- Obtain exact sim_ns from a native armed event whose boot/PID/epoch is validated.
- Close the command window at native_arm + 119 simulation seconds; reserve the final 1 simulation second for zero-drain, derived from the existing stopped-goal hold.
- This changes the effective maximum active command window from 120 to 119 s. Disclose and freeze it uniformly for Nav2/PPO/SAC before the next held-out execution. Do not describe it as a 120 s active window.
- The supervisor holds zero until parameter-cutoff ACK and explicit confirmation succeed; old candidates are rejected. Confirmation does not arm automatically.
- Reaching cutoff, a stale/rewound clock or an invalid epoch locally latches zero and prevents re-arm in the same session.
- Native downstream continues receiving zero to retain its lease until native 120 s. Gazebo scheduled_stop does not replace the native timeout.
- Do not forecast a wall deadline from real-time factor.
- Tracing retains legacy downstream payload identity and adds independent emitter_pid/emitter_boot_id to identify the process actually recording the timestamp.

## Offline verification

`ai/evidence/terminal_command_drain_20261209/run_emitter_regression.sh`:
814 pytest PASS, 3 warnings; compileall and git diff --check exit 0. Logs are in the same directory.
Tests cover cutoff -1/0/+1 ns, ACK/confirmation interlock, stale clock/epoch, old candidates, arm after latch, PID/boot/clock mismatch, invalid native origin and preservation of deadline 120/hold 1.

The separate verifier checks accepted→confirmed→latched→native timeout; every nonzero publish must occur inside the confirmed window. Downstream zero must precede timeout, with no later refresh. Observed clock skew plus maximum timer sim gap must remain below the 1 s margin. This is an observed bound, not a worst-case scheduler guarantee.

## Runtime qualification

Zero-only 120 sim integration: NOT RUN when this report was created. Do not reopen motion before it passes and raw traces are reviewed. Moving-stop with the new guard: NOT RUN. New held-out execution: NOT RUN. Historical FAIL labels remain unchanged.

## Runtime result — zero_native_timeout_01

**FAIL / motion gate BLOCKED.** Do not retry qualification or open motion.
Raw: `ai/evidence/terminal_command_drain_20261209/zero_native_timeout_01/`;
analysis: `zero_native_timeout_01_analysis.json`, `zero_native_timeout_01_scan_failure_window.json`.

Cutoff was accepted and confirmation recorded. The run aborted with scan_stale at sim 19.345 s before reaching cutoff, so it does not evaluate runtime latch/native 120 s. The failure event records scan receipt age 312.721 ms, clock age 10.046 ms, odom 38.552 ms, TF 38.021 ms, downstream source 38.464 ms. ROS/native Gazebo observations both lacked a scan over this interval: ROS gap 352.670 ms, Gazebo-observation gap 373.260 ms; scan source stamps remain 34 ms sim apart. The clock still delivered 50 messages around the failure, with maximum gap 40.719 ms. No actual Gazebo sensor-publish timestamp or concurrent host resource trace was captured, so renderer/CPU/battery/middleware is not established as root cause.

All 871 rows in final_commands.csv are zero; the later exception snapshot also observed 882 zero commands. These are different observation windows. `zero_native_timeout_01_publications.json` counts actual supervisor publish calls; it does not claim exact Twist matching. There are 0 watchdog_expired and 0 native episode_timeout events because of early abort. No Nav2 goal was sent and there were 0 Nav2 commands. Container exit 0; cleanup completed.

Read-only review required, and offline checks now include, native arm before acceptance, ordered ground source timestamps, and actual continuing lease refresh between latch and native timeout with maximum gap ≤300 ms. Final regression at this point: **819 pytest PASS**, 3 warnings, reviewed_pytest.log; compileall/diff-check exit 0. Two ROS packages build PASS exit 0, 86 s, colcon_build.log. The first build script failed before building because set-u was incompatible with ROS setup; ros_build_first_launcher_failure.json is retained. Script 02 corrected the launcher and built successfully. Installed ROS was not modified.

Moving-stop with the new guard: **NOT RUN**. Terminal zero-drain runtime acceptance: **NOT RUN through deadline because the run FAILED scan_stale**; this run is not guard acceptance evidence. New held-out execution and C4 release: **BLOCKED/NO-GO**. Historical 304.510 ms / 318.592 ms / rclpy causes remain UNRESOLVED.

## Native-update classification correction and rerun

The 2 ms zero run 01 reached native 120 s, but its raw result remains **FAIL** in the verifier. Native status `wall=` is sampled at PreUpdate entry; Trace() samples its clock 8.768 microseconds later in the same PreUpdate. Both have sim_ns 134922000000 at the hard deadline. Source command_watchdog.cpp confirms the order: now→timeout Trace→latched state→status using the earlier now. No watchdog expiry or nonzero publish occurred. This is verifier misclassification of two different sampling instants, not early controller lease loss.

The verifier now classifies terminal status by native simulation update: episode_timeout is accepted only when sim_ns matches the native event/hard deadline and wheel targets are zero. A status 1 ns early, a different sim update, state expired or nonzero wheel targets is rejected; no wall epsilon is added. Final tests **824 PASS**; compileall/diff-check 0. Offline replay 01 is separately PASS in `zero_native_timeout_physics2ms_01_offline_replay.json`; raw FAIL remains unchanged.

After correction, the new runtime session `zero_native_timeout_physics2ms_02/` **PASS**, exit 0, phase stage_c_terminal_drain_zero_qualification. Authoritative arm 14.100 s, command cutoff 133.100 s (=arm+119), native timeout 134.100 s (=arm+120). Guard latch 133.12… s; measured clock skew 46 ms sim + maximum tick gap 62 ms sim = 108 ms sim, below the 1000 ms margin. There are 26 lease_refresh events in the drain, maximum lease gap 56.211 ms wall. Only zero is published after latch; first downstream zero is observed 17.312 ms after latch. Native timeout remains independent and is not replaced by scheduled_stop. Stop metrics in this zero run are not moving-stop evidence; pre_latch_odometry_motion_observed=false.

The 2 ms profile is a validation performance candidate, not a benchmark-wide freeze. Moving-stop/navigation with these 2 ms dynamics or the new guard has not run at this record; those items are **NOT RUN**. C4 remains NO-GO. Consider bounded requalification only after reviewing the raw PASS; historical 304.510 ms / 318.592 ms / rclpy issues are not resolved by it.
