# B1b — E-stop probe recovery and candidate blocking before acknowledgement

Date 2026-12-08. Branch `feat/gazebo-policy-adapter`, HEAD `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`. The working tree preserves previous changes; no commit/push/merge.

## Current conclusion

The Python Gazebo request failure mechanism with concurrent subscriptions has been reproduced, the probe path has been fixed using a separate native C++ process, and zero-only integration has been verified. It has also been reproduced and fixed that a candidate created before lease acknowledgement but delivered after acknowledgement could still pass through the supervisor. The zero-only results have not been used to declare B1b motion complete.

The historical `policy_checked_10` 304.510 ms, publish 318.592 ms and rclpy RuntimeError failures remain UNRESOLVED. The failed E-stop probe on 07/12 did not save the tuple or service handler boundaries, so the exact cause of that historical occurrence cannot be asserted from the new fixture.

## Transport evidence

Independent fixture without a robot, running in a separate partition, with a C++ responder providing Boolean true/false responses, handler failure and missing provider. Installed gz-transport13 13.6.0, gz-msgs10 10.4.0, Python 3.12.3, ROS Jazzy. All fixture time comparisons use CLOCK_MONOTONIC and boot `52dd9e54-ea03-480f-b64d-38c797ce6fe3`; no time subtraction against logs from previous boots.

- The native client distinguishes request completion, handler success and Boolean response.
- Python without a subscription receives valid true/false responses within 202–205 ms. A false response with empty serialized bytes is valid protobuf.
- When the Python client concurrently receives a tick subscription, both false and true requests time out at 1500.802/1500.604 ms even though the server handler has run. Heartbeat gap 1504.549/1505.326 ms; thread CPU only about 0.55/0.33 ms. Low CPU alone does not identify the cause; here there are also subscription/no-subscription controls and upstream source.
- Python returns result=true even when the server handler returns failure; that Python boolean must not be used as evidence of handler success.
- Upstream fixes this exact mechanism of holding the GIL in RequestRaw, preventing the transport reception thread from acquiring the GIL for the subscription callback and processing the service response: [commit b5ce18e](https://github.com/gazebosim/gz-transport/commit/b5ce18eec56dab1bc6ebb3c450d5973ff7baa4b3). This is a reference source; the fixture runs the actually installed library. No patch or upgrade of the installed ROS/Gazebo.

Raw: `../evidence/estop_probe_diagnosis_20261208_01/fixture_run_02/`, including server timestamps, client heartbeat/ticks and stdout/stderr for each case. Reproduction code is in `fixture/`. The first fixture ran no cases because the build in /tmp no longer existed; the error is retained in `fixture_attempt_01_error.txt`. The cause of the temporary directory's disappearance has not been proven. The build was moved to audit_sandbox and a WSL session with a bounded lifetime was retained.

## Changes

- `src/robot_aplus_simulation/src/watchdog_readiness_probe.cpp`: one read-only Boolean=false request, no publisher, no arm, no retry. Separately records executed/service_success/response_data, PID/TID, boot ID and start/request/completion times. Does not increase the existing 1500 ms timeout.
- `ai/src/robot_aplus_rl/watchdog_readiness_probe.py`: runs the helper in a separate process, keeps the caller's executor/heartbeat active, saves raw output directly, rejects missing logs, incorrect boot/PID/service/clock, timeout, handler failure or latched state.
- The independent abort guard's verifier and readiness use the helper. The abort true path, already running in a separate process, is retained; the E-stop callback adds two entry/return traces using the existing writer.
- The supervisor records the acknowledgement boundary and accepts only candidates with a source creation timestamp greater than that boundary. Candidates delayed across the boundary are not replayed.

The new helper fixture correctly rejects latched, handler failure and missing provider. The parent callback remains active while the child waits; maximum heartbeat gap 5.688 ms. This is a fixture responsiveness comparison, not an overhead benchmark for the entire stack.

## Regression and integration

| Check | Result |
|---|---|
| Regression before candidate boundary fix | 368 PASS |
| Regression reproducing an old candidate arriving after ack | 2 intentional FAIL, raw `candidate_boundary_before.log`; mock output 0.006 m/s |
| All tests after candidate boundary fix | 370 PASS, exit 0 |
| Two ROS packages | Build PASS, exit 0 |
| py_compile / git diff --check | PASS, exit 0 |
| Zero-only pre-arm after native probe | PASS: 110 final zero, 86 receive/refresh, max lease age 146.135 ms |
| Independent abort guard zero-only | PASS: 126 final zero, pre-E-stop max lease age 148.638 ms; guard observed trigger and downstream latch |
| Zero-only after candidate boundary fix | PASS: 119 final zero, max lease age 148.147 ms |
| PPO/SAC motion with new code | NOT RUN |
| Moving-stop with new code | NOT RUN |

Exact commands and exit codes are in `*_result.json`, `*_command.json`, `*_exit.json`; build/test stdout/stderr are in the same evidence directory. The first test used a venv with incorrect plugin configuration and exited 3 because the ROS launch plugin lacked lark on sys.path; `pytest.log` is retained. The correct command reused the system interpreter + existing venv site-packages and PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 as in previous repo commands; no package installation. Two helper test attempts with import errors due to an incomplete launch environment are also retained and do not count as PASS tests.

All three Gazebo sessions had no ground-truth displacement, no nonzero final command, and no watchdog_expired. Trace writer completed, dropped=0. The first session had two watchdog status ages of 328.085/308.798 ms at startup before supervisor creation; they were not used to arm. The abort guard session had command_age 437.522 ms at the correlated stop received after E-stop had latched; that is age after explicit stop, not an active lease violation.

## Handshake limits and gate

The new checks prove native readiness, explicit arm/lease acknowledgement and the zero-only stop path. The mock regression proves that old candidates do not cross the boundary. The watchdog currently accepts only one successful arm per instance (`!armed_`), with reset/recovery using a new epoch and respawn; support for arbitrary multiple arm generations in the same instance has not been claimed. The downstream motion budget still starts at OnArm and is not extended by status ack. The 300 ms watchdog and 0.85 s stop acceptance have not been relaxed.

The B1b policy motion gate has not closed acceptance: reliability qualification and moving-stop/current policy path are required under the safety gate. Three zero-only tests with different objectives do not count as a 10/10 qualification sequence. Stage C benchmark and motion completion cannot be inferred from these results.

An update was sent to the Chrome chat at the exact URL specified by the user. The ChatGPT review is saved with the evidence; the Boolean table in the first response reversed semantics and was challenged using the actual source. External advice was not used as a substitute for tests or authorization.


## Post-fix qualification — 10 independent sessions

**PASS 10/10** on the exact frozen source manifest. Total 1.080 final commands, all zero; no watchdog expiration or ground-truth displacement. Max lease age 156.532 ms; max status source age 85.800 ms. Owner GID matches the supervisor process, publication call/return is complete, writer dropped=0, lease acknowledgement has a creation boundary and correlated stop is present in all 10 traces. Each session has separate output/partition/process; no automatic retry and the batch stops at the first failure. Raw and per-session commands: `../evidence/estop_probe_diagnosis_20261208_01/strict_zero_qualification/summary.json`; independent trace check: `independent_trace_audit.json`.

This result completes zero-only qualification for the current code. Moving-stop and policy motion on the final fix remain NOT RUN; B1b completion or resolution of the historical timing failure causes is not claimed.


## Motion qualification update 08/12/2026

Forward synthetic stop and two combined arcs ±0,04 rad/s both PASS in separate Gazebo sessions: each run has ground-truth motion before stop, every final command after the deadline is zero, odometry/Gazebo stop is below 0,85 s and there is no watchdog expiration. Subsequent SAC bounded 0,5 s **FAIL because there was no motion before stop**. The direct cause according to the timeline is that the 500 ms window started before the Gazebo arm request, while the CLI arm transaction took 642,668 ms and the fresh lease ACK arrived after the deadline; pre-ACK candidates were correctly rejected and there was no nonzero final command. The 10 previous zero-only sessions had arm CLI 363,494–647,565 ms, median 469,725 ms. The internal component responsible for the CLI latency has not yet been identified. The worker created 94 candidates (63 nonzero), but all 569 final commands were zero, pose was unchanged, watchdog E-stop/zero targets and no expiry. There was no policy-motion retry. See [`sac_bounded_window_analysis_2026-12-08.md`](sac_bounded_window_analysis_2026-12-08.md) and raw `../evidence/estop_probe_diagnosis_20261208_01/`. The historical 304,510 ms/318,592 ms/rclpy failure remains UNRESOLVED.
