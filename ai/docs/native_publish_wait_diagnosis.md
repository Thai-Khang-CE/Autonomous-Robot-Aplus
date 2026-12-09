# Locating lock wait time in ROS publish

**Gate 1 remains BLOCKED.** The instrumentation observed actual mutex calls inside the supervisor's `publish()` and identified the correct call site under an intentional wait. Two Gazebo zero-only sessions did not reproduce the historical failure. The root cause of the 304,510 ms lease expiration and the native root cause of the futex wait in run 06 remain **UNRESOLVED**.

## Instrumentation

- `LD_PRELOAD` applies only to the supervisor process in the diagnostic harness. A scope follows each `/cmd_vel` publish. The existing guard checks that all six Twist components are zero and exposes ongoing publication to an external observer through mmap.
- The `pthread_mutex_lock` wrapper calls the original glibc function, counts calls within the scope and stores up to 16 waits of 2 ms or longer in thread memory. Only after publish returns does it resolve the library/function containing the address and put the record in the existing trace queue.
- Records are joined by host sequence within the same supervisor and include PID, TID, boot ID and `CLOCK_MONOTONIC`. Command trace, probe and Gazebo confirm the same boot. Zero Twist is not used to match identity across middleware.
- Duration and call site are measured for mutexes passing through the wrapped symbol when the call returns. This probe cannot observe futexes inside other APIs, internal locks bypassing the wrapper, the lock-holding thread or a permanently hung publish. The existing observer continues probing the native stack at the 50 ms threshold. The preload trial is diagnostic only. Time between the outer trace and native scope includes wrapper code and trace recording. This is not a separate measurement of the probe's effect on middleware.

## Results

| Test | Status | Metrics |
| --- | --- | --- |
| Test mutex held for approximately 80 ms | PASS | Probe recorded 80,133 ms, correctly identifying `take_fixture_lock` in `libtest_wait_fixture.so`. The same mutex when not held produced no wait record ≥2 ms. |
| Gazebo disarmed 35,005 s | PASS | 1.151 zero publishes matched the scope and 30.352 wrapped mutex calls. 824 refreshes, maximum command age at receive 126,007 ms. Maximum publish 11,863 ms. |
| Gazebo disarmed with 8 DDS subscriber creation/destruction cycles | PASS | All cycles received zero, totaling 105 Twist. 1.122 zero publishes matched the scope and 29.840 wrapped mutex calls. 799 refreshes, maximum command age at receive 145,096 ms. Maximum publish 9,078 ms. |
| Reproduction of the stall in `publish()` | NOT REPRODUCED | No waits ≥2 ms in observed mutex calls, no watchdog expiration, no stack capture triggered and no arm transition in either session. |
| Production fix, post-fix qualification, motion | NOT RUN | Insufficient evidence yet to change mutexes, middleware or QoS in production. |

The DDS session only changed the lifecycle of a diagnostic subscriber in an isolated domain, preserving supervisor, watchdog, bridge and publish ownership. The 8 subscriber creation/destruction cycles had handshakes and actual data receipt. Failure to reproduce a stall under this load only limits the discovery hypothesis for the tested scenario. It does not exclude other forms of contention or host CPU allocation.

Both sessions stopped with a correlated stop event. The 300 ms and 0,85 s thresholds were preserved under the contract. Historical lease expirations retain their FAIL results. A natural stall with the same symptoms, the same scope and a stack or futex location is the missing evidence before confirming a root-cause fix.

## Evidence

`../evidence/native_publish_wait_probe/` contains the C/Python probe, smoke, two runners, traces and summary results `analysis_fixture_01.json`, `analysis_discovery_01.json`, `discovery_cycles.json`. The probe binary was built locally with `gcc -Wall -Wextra -Werror -O2 -g -fPIC -shared -Wl,-z,defs` and falls under the Git ignore pattern for `.so`.

`regression/` retains the initial pytest exit 3 caused by running with a venv Python missing `lark` for the ROS `launch_testing` plugin; both package builds, py_compile and diff check exit 0. The comparison runner uses system Python with ROS dependencies and injects the venv site-packages for pytest/SB3, retaining logs in `regression_02/`.

Regression with the comparison runner: 210 pytest PASS. Both ROS package builds PASS. py_compile and git diff --check PASS. NumPy ABI warnings from ROS extensions and Axes3D remain in the logs; the suite returned exit 0.

Git HEAD `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158` on branch `feat/gazebo-policy-adapter`. There are 12 modified tracked files and 81 untracked entries in normal mode, no staged diff. Details in `git_status_and_diff.json`.


## Results after Fast DDS and teardown remediation

The next session captured a 302,478 ms Fast DDS mutex wait at RTPSWriter::send_nts(). The loopback UDPv4 configuration and new teardown achieved 10/10 zero-only preflights. See [fix and evidence](fastdds_loopback_remediation.md).
