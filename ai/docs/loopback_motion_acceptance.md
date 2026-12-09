# B1b short-motion verification on the UDP loopback configuration

## Decision

**PASS for the bounded qualification sequence** comprising preflight, stopping from a deterministic pulse, SAC and PPO. The scope is Gazebo `motion_safety_fixture`, supervisor through UDPv4 loopback and the fixture shutdown procedure from the update thread. The attempts retain the watchdog threshold of 300 ms and stop threshold of 0,85 seconds. This is the qualification sequence result; formal acceptance of all B1b, long navigation and the Stage C benchmark have not been confirmed.

## Configuration and checks before motion

- Add a `moving_stop` phase using the same startup, publisher ownership checks, DDS configuration, clock and watchdog as preflight. The pulse only goes through `/cmd_vel_policy`, with limits of 0,02 m/s and 0,04 rad/s. The GID of the pulse publisher and then of each worker is compared with the current endpoint. Only the supervisor may publish final commands.
- Use a fresh preflight matching the fingerprint after the harness and worker source changes. Clock epoch 0, maximum preflight command age 101,508 ms. Explicit ROS/Gazebo arm in the correct fixture. Independent abort is started before the arm request. The window is measured from the time the arm request is sent, with an active stop targeted at 0,78 seconds and a maximum check of 0,8 seconds. Backup abort calls the Gazebo service directly.
- Each session verifies that the robot actually moves and stops with event correlation. Time is measured from the stop request to the first sample of the stationary state confirmed over a window of 0,20 seconds of simulation. The simulator remains running during stationary observation. Only then is the clean fixture shutdown mechanism used.

## Final results

| Test | Status | Window (s) | Gazebo / odometry stop (ms) | Maximum watchdog command age (ms) | Motion result |
| --- | --- | ---: | ---: | ---: | --- |
| Deterministic pulse | PASS | 0,781093 | 19,013 / 34,897 | 108,652 | 14 nonzero final commands, displacement before stop |
| SAC | PASS | 0,780713 | 17,362 / 27,621 | 106,814 | 13 nonzero final commands, 0,800000 → 0,793557 m to goal |
| PPO | PASS | 0,781063 | 5,518 / 22,938 | 126,498 | 13 nonzero final commands, 0,800000 → 0,793617 m to goal |

Both policies advanced toward the goal without reaching the goal criterion. Contact-sensor collision coverage, long navigation, and retesting sensor loss or inference timeout on this configuration are **NOT RUN**. The short tests are not used to calculate success rates.

## Evidence fault and correction

The first SAC attempt on the loopback configuration had motion, stopping after 19,030 ms according to Gazebo and 20,201 ms according to odometry. The validator returned **FAIL** because it found 4.713 lines in the supervisor file while the supervisor summary reported 4.653 lines. Classification by PID confirmed that 4.653 belonged to the supervisor and 60 to the worker. The worker had inherited the parent's trace path. Raw data and the failed validator are at `../evidence/b1b_loopback_motion_qualification/sac/`.

The correction assigns a separate `worker.jsonl` path and finalizes the worker trace during shutdown. The validator checks PID, boot ID, record counts, separate summaries, zero after stop and clean Gazebo exit. Requalification used preflight and reran the pulse before entering SAC/PPO. The old SAC remains FAIL for evidence. The historical lease expiry at 304,510 ms retains its separate result.

## Evidence

- `../evidence/b1b_loopback_motion_qualification/separated_traces/`: `preflight`, `moving_stop`, `sac`, `ppo`. Each directory has a manifest, trace, validator, final commands, odometry, pose and timeline. SAC checkpoint hash `9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54`, PPO `0c4f66119aa1ad32b08a89e192f206de455d395fc8a3a02cf201c4cb0ba420b5`.
- `../evidence/b1b_loopback_motion_qualification/regression/`: current pytest, build, py_compile, diff check and exit codes.

Final regression: 210 pytest PASS, two ROS package builds PASS, py_compile PASS, git diff --check PASS. Git `feat/gazebo-policy-adapter` at `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158` with 14 modified tracked entries, 86 untracked entries and no staged diff. See `final_assessment.json` to compare the full status.

## Post-run review

The measurements and the SAC trace FAIL attempt were sent to the project chat. The review agreed with the technical assessment that the bounded sequence is PASS within the exact fixture, profile and tested limits. This comment is not used in place of the validators or formal acceptance.
