<!-- English translation; original record unchanged. Source: ai/evidence/wsl_clock_rate_recovery_20261208/report_snapshots_before_fallback_update/runtime_prearm_stall_analysis.md; SHA256: fa561a4abf7a9781a4aa339b89fc80717904d0ba0c003a984c2137338d9bb264 -->

# Runtime Pre-arm Stall Analysis on the Validation World

## Latest update - WSL clock and qualification remediation, 2026-12-08

**The runtime pre-arm blocker was cleared on the validated profile.** Windows QPC measurements found WSL MONOTONIC running 3.108% slow while Ubuntu timesyncd and Hyper-V implicit synchronization were both active. timesyncd was disabled and Hyper-V retained; clocksource, QoS, executor, and safety limits were unchanged. The final 866.735 s window had a rate error of +102.55 ppm. 10/10 zero-only runs passed on the same source fingerprint, with 1,237 final commands all zero, a maximum lease age of 143.537 ms, and cooperative shutdown/complete traces with no forced kill.

Bounded arcs and the 0.8 s PPO/SAC checks produced real motion and passed their stop checks. The new correlated SAC E-stop stopped in 0.026012/0.053767 s; SAC inference timeout in 0.197447/0.241749 s; and PPO LiDAR loss in 0.289301/0.360209 s (Gazebo/odometry), all below 0.85 s, with no automatic re-arm. Current verification passed 430 pytest tests, 2 ROS package builds, 67 Python compilation checks, and diff-check. The watchdog remains at 300 ms, heartbeat at 250 ms, and stop limit at 0.85 s.

**PASS covers startup/bounded integration and tested faults; full B1b/Stage C is incomplete.** No goal was reached; longer runs/benchmark are NOT RUN in this round. Supervisor/command-bridge termination from nonzero motion has not been repeated on the new clock profile. Historical 304.510 ms / 318.592 ms / rclpy causes remain UNRESOLVED; FAIL is not relabeled. Older BLOCKED/PASS decisions below are historical for their run/fingerprint.

[Root configuration analysis, complete results, limits and raw evidence](wsl_clock_rate_remediation.md) · [Auditable summary](../evidence/wsl_clock_rate_recovery_20261208/current_verification_summary.json).

## Decision

**B1b BLOCKED, runtime cause UNRESOLVED.** The cooperative shutdown change passed 10/10 zero-only; the subsequent PPO attempt FAILed before arm at watchdog 311.737ms. No evidence-supported runtime fix exists; later diagnostic runs are not called post-fix qualification. SAC after the failure, longer navigation, and the Stage C benchmark are **NOT RUN**.

Keep HEAD `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`, the dirty tree, and all history. Do not change the 300ms watchdog, 0.85s E-stop, 250ms harness heartbeat, speed/acceleration, QoS, or executor architecture. The production change in this turn is the lifecycle shutdown change in [cooperative shutdown verification](cooperative_shutdown_verification.md); runtime instrumentation below is confined to evidence/sandbox.

## PPO run that closed the gate

Raw evidence: `ai/evidence/cooperative_shutdown_validation_20261208/ppo_01/`, including `prearm_gap_analysis.json`, supervisor/native watchdog JSONL, CSV clock/odom/final commands, launch/worker logs, source identities, and writer summaries.

Supervisor PID/TID 29436, watchdog PID 29252, same boot `52dd9e54-ea03-480f-b64d-38c797ce6fe3` and CLOCK_MONOTONIC. Python source wall timestamps are compared using source/interpreter/boot; simulation time is separate. Zero Twist messages are not matched by payload.

| Milestone | Monotonic ns |
|---|---:|
| Supervisor publish49 actual call |27477319883800|
| Gazebo command_receive / lease_refresh (last) |27477329353682 /27477329417842|
| Supervisor publish49 actual return |27477329958569|
| Downstream status callback (last observed before the gap) |27477346496785|
| Watchdog expired, age311.737ms, sim2.266s |27477641247340|
| Timer46 start |27477642176764|
| Supervisor publish50 actual call / return |27477644819151 /27477645236239|

The interval with no publish call was **314.860582ms**; timer45→46 was **323.197916ms**. Publish50 took only **0.417088ms**. Expiration occurred before timer46/publish50. This is direct evidence that the sender did not call publish during the gap; it is not evidence that the bridge dropped a specific command. Receipt/refresh timestamps do not uniquely identify publish49, although their ordering is consistent.

During the gap, the observer still received 33 clock samples (sim2.234→2.266s), two odometry messages, and seven status messages. The worker had policy decisions/candidates about 207–247ms after publish49. Therefore, we cannot say the entire VM was continuously idle for 315ms. No `/proc`/scheduler/native-lock capture exists for this FAIL run; executor, lock/GIL, and descheduling cannot be distinguished. A small thread-CPU increase is insufficient to identify the cause.

No arm attempt occurred. 376 observed final Twist commands were all zero; 681 watchdog status records all had zero wheel targets, and pose `x=-0.85,y=-0.15,yaw=0.463186` was unchanged. Fail-closed behavior worked. Expiry before arm remains a **FAIL under the strict startup contract**; it is not a PASS simply because the robot did not move. Cooperative teardown remained clean, launch0, writer joined/dropped0.

## Measurement design and preserved tooling failures

`observation_01` was intended to use sitecustomize to prohibit arm, but the patch affected the imported class; `python -m` instead created the class under `__main__`. Arm still occurred, with 11 nonzero final commands; PPO 0.8s pulse stopped in Gazebo 0.033879s/odom 0.263712s. The original runtime PASS is retained; `diagnostic_classification.json` marks this as **FAIL for the zero-only objective**, and it is not counted in qualification. This was a diagnostic-harness failure, not evidence that runtime was fixed. The user was clearly notified.

`observation_02` FAILed before simulator creation because the derived path protocol was a str rather than Path; `observation_03` FAILed before arm because the derived relative path could not find the independent abort script. The 301.093ms expiry in observation03 occurred during cleanup after the supervisor had stopped publishing; it is not classified as an in-arm failure. Artifacts/console/exit codes are retained. These tooling failures are not used to explain PPO 311.737ms.

The diagnostic was fixed with an **unconditional raise at the same AST scope before the first arm call**; protocol path/abort helper use absolute repository paths. AST and py_compile verified that the arm call comes after the guard. `observation_04/05/06` and `native_07/08/09` verified actual arm transitions 0, nonzero final 0. The runs intentionally ended with `DIAGNOSTIC_COMPLETE_ZERO_ONLY_NO_ARM`, so the original result FAIL/exit1 remains; the sidecar only records diagnostic completion. They are not relabeled strict-preflight PASS.

## Instrumentation and results

A read-only sampler ran as root and read `/proc/<pid>/task/<tid>/{stat,schedstat,syscall,wchan,status}`. PID/start ticks/boot were checked in the Ubuntu namespace; local TID was not confused with kernel TID. `/proc` reads are non-atomic; the interval was about 5ms, short waits may be missed, and the reader is also subject to scheduling.

Optional wrappers, only in the diagnostic supervisor, recorded wall/thread CPU around subscription callbacks, native take, ready-callback wait, add/remove node, and spin_once. Slow operations ≥10ms were written through an async trace. GC callbacks also tracked pauses >10ms. The actual single-threaded executor/default callback groups were retained; installed ROS was not modified.

The native TLS scope reused the repository probe mutex and added cond/sem wait; LD_PRELOAD was used only on the diagnostic supervisor. The library is at `/home/nvviet05/robot_aplus_ws/audit_sandbox/libaplus_wait_scope_v2.so`, source `wait_scope_v2.c`, with no binary added to source/project artifacts. The scope uses PyDLL so it does not release the GIL itself while enabling/disabling. The first smoke test hooked cond but did not see Python Condition use the semaphore: FAIL is retained. V2 recorded the correct 40.344652ms wait from `PyThread_acquire_lock_timed`, dropped0. This validates the tool; it is not the cause of the historical delay.

| Run | Arm | Nonzero final | Max publish ms | Max gap ms | Max receive-age ms |
|---|---:|---:|---:|---:|---:|
| observation_01 | 1 | 11 | 22.263 | 102.763 | 136.799 |
| observation_03 | 0 | 0 | 12.684 | 86.548 | 86.879 |
| observation_04 | 0 | 0 | 12.729 | 67.077 | 152.304 |
| observation_05 | 0 | 0 | 3.021 | 57.668 | 151.653 |
| observation_06 | 0 | 0 | 11.624 | 67.272 | 150.718 |
| native_07 | 0 | 0 | 4.830 | 70.832 | 142.948 |
| native_08 | 0 | 0 | 23.777 | 60.048 | 141.397 |
| native_09 | 0 | 0 | 3.023 | 61.470 | 108.146 |

The zero-only diagnostic runs completed without expiry in the tested pre-teardown windows; **the 315ms event was not reproduced**. The longest native waits were about 48.3ms in Fast DDS `WaitSetImpl::wait`, result ETIMEDOUT, consistent with a 50ms wait timeout. Some short waits from libpython were also recorded. There is no evidence of a native wait >300ms, GC pause, or callback >300ms in these runs. This does not establish that such events cannot occur in another run.

Call/return counters matched, writer summaries were complete/dropped0, and native sequence was continuous. Raw syscalls, schedstat, and PID/start/namespace evidence are kept separately by run. CPU time from one thread/process was not used for another. The wrapper records only slow operations, so it is not a full instruction trace.

## Overhead and observability limits

Microbenchmark of 20000 iterations: empty-scope control median 81ns, native begin/end median 205ns, p95=247ns, max 46.608us. This excludes JSON serialization, dladdr, and scheduling in the simulator. Sampler mean cost was about 0.3–0.7ms/iteration; max 27–96ms across variants, including reader descheduling itself. Active sampling may be significant on a single CPU. Differences between non-concurrent runs are not used to claim that tracing improved runtime.

Instrumentation may change timing; no reproducible failing control is available for causal A/B. Bridge event timestamps were not recaptured because bridge tracing had been completed in the prior investigation; unobserved timestamps are not inferred. The new run’s root cause is localized only to **the sender timer/executor not calling publish in time**; the lower-level mechanism was not observed during the failure.

## Regression and status

Production changes ran through the full suite: first run 1 FAIL/429 PASS because blocked-worker setup `ready.wait(8)` did not finish; focused unchanged test PASS; unchanged full follow-up **430 PASS**, one Matplotlib warning. Both ROS package builds, py_compile, and diff-check all exited 0; exact commands/results are at `ai/evidence/cooperative_shutdown_validation_20261208/regression_full_followup/`. Runtime diagnostics made no further production-code changes. The timeout was not increased to make the test pass.

The Orca notification check was attempted with the exact user-provided command. The CLI rejected it as `consumer_fenced`: the current terminal attested as `term_e09820fe-ce71-4a85-9405-43e9b61a782a` could not be read under identity `term_0f94cad5-809c-4c59-b188-2ee655bb3056`; effectsApplied=false. Fencing was not bypassed and the old terminal was not impersonated. The mailbox error is not used as the runtime cause.

Historical watchdog 304.510ms, publish 318.592ms, and rclpy RuntimeError remain **UNRESOLVED**. The goal is not complete. There is no evidence-supported runtime correction to open post-fix 10-run policy qualification; the new data only clarifies the delay location and builds tools to distinguish native wait/runqueue if it recurs. Gate1 remains **BLOCKED**, and Stage C motion/benchmark is not opened by these results.

## Actual scheduler data collected without a false PID claim

The diagnosis continued with a private ftrace instance, `trace_clock=mono`, filtered only to the supervisor TID. A marker emitted by the thread itself recorded local PID/TID 34325; the marker header and sched events recorded 672. Snapshot `/proc/34325/task/34325/{status,stat,ns/pid}` and supervisor identity confirmed the same lifecycle/start_ticks/boot. The marker timestamp differed by 324974ns from the Python timestamp taken before open/write; the TID value from this run is not reused for another run.

A regular-user driver verified it could write the marker before launching the simulator. Only the correct trace_marker of the private instance was bound to a temporary file; tracefs directory permissions were not opened and the production constructor was not changed. The first probe with tracing disabled encountered EBADF, **and Gazebo was not launched**; it was preserved. The next probe enabled the trace buffer before the access check, used unbuffered os.write, and succeeded. On completion, the driver disabled events, unmounted only its private marker, and removed only the instance it had just created; the lifecycle log confirms cleanup. No global tracing, ptrace, or scheduler policy was changed.

`scheduler_01` retained the no-arm guard and loaded PPO worker, then observed for 60s after readiness. The original result FAIL/exit1 was the planned end of the diagnostic, not relabeled strict PASS. **1351 observed final commands were all zero, 0 arm transitions, 0 watchdog expirations; maximum receive age 143.298ms.**

94481 scheduler events, 33574 off-CPU segments, overrun/dropped0. Classification from sched_switch prev_state and sched_wakeup: maximum off-CPU 100.147ms; maximum known runqueue 20.226ms; maximum known sleeping/blocked 100.127ms, measured across the entire captured lifecycle including cleanup. The maxima need not belong to the same segment and are not added. `R` is treated as runnable; `S/D` are separated into blocked and runnable only when a corresponding wakeup exists; missing wakeup remains unknown. Not every futex is interpreted as a DDS mutex or GIL.

Actual publish max 5.619ms, max gap 65.936ms, native spin scope max 51.995ms, native wait max 46.577ms. The 315ms event was not reproduced in this window. Kernel scheduling was **OBSERVED for the actual supervisor**, resolving the mapping issue in the prior diagnostic; this does not prove scheduling caused the historical failure.

Raw evidence: `scheduler_capture2/{mapping.json,scheduler.trace,per_cpu_stats.txt,offcpu_segments.csv,publish_gap_segments.json,analysis.json,lifecycle.jsonl}`, `scheduler_01/`; scripts `capture_scheduler2.py`, `analyze_scheduler.py`, `observe_scheduler_prearm.py`, `scheduler_diagnostic/sitecustomize.py`. Running the parser as a regular user raised PermissionError when creating analysis in the root-owned capture directory; rerunning the parser as root after capture succeeded, with no simulator rerun. The file-export permission issue is not treated as a runtime fault.

Ftrace lost no records in this run; a comparable untraced baseline has not reproduced the failure, so observer effect is still not fully quantified. Production runtime source matched 16 fingerprints of all 10 zero runs after all diagnostics. Gate remains BLOCKED and root cause remains UNRESOLVED.

## Git and preservation

Branch `feat/gazebo-policy-adapter`; HEAD `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`; main remains `063012aa6fc618045ee6b0875ef1aaf56db14306`. Final snapshot: **19 tracked modified, 226 untracked entries in normal git status, 0 staged**. Exact listing: `ai/evidence/runtime_prearm_stall_20261208/git_status_final.txt`; diff stat: `git_diff_stat_final.txt`; tracked patch and source snapshots/SHA manifests are preserved. A pre-existing untracked core dump was preserved and not added to the commit. No commit, push, merge, main change, Overleaf edit, or checkpoint modification.

## Final startup sequence results with scheduler and new GIL evidence

All 10 sessions `scheduler_startup_01..10` completed with the no-arm guard active; 4598 observed final commands were all zero, 0 arm, 0 expiry, 0 trace overrun. These are **10 diagnostic windows, not 10 strict arm preflights**; do not add them to prior zero-only qualification or treat them as post-fix acceptance because runtime was not changed.

| Startup diagnostic | Zero final | Max gap ms | Max runnable wait ms |
|---|---:|---:|---:|
| scheduler_startup_01 | 461 | 64.840 | 6.348 |
| scheduler_startup_02 | 459 | 63.524 | 6.599 |
| scheduler_startup_03 | 459 | 54.550 | 13.892 |
| scheduler_startup_04 | 436 | 70.879 | 8.587 |
| scheduler_startup_05 | 488 | 85.201 | 9.199 |
| scheduler_startup_06 | 463 | 61.870 | 6.946 |
| scheduler_startup_07 | 486 | 80.447 | 11.617 |
| scheduler_startup_08 | 435 | 61.955 | 8.523 |
| scheduler_startup_09 | 466 | 76.219 | 9.500 |
| scheduler_startup_10 | 445 | 187.056 | 56.547 |

Startup10 measured a gap worth analyzing although it did not exceed 300ms:

- Publisher19 return29945429223591ns → publisher20 call29945616279183ns: **187.055592ms**.
- Native spin29945434197543→29945616442395ns; CPU14.595032ms.
- A `pthread_cond_timedwait` from CPython started at 29945442745007ns and lasted **165.651163ms**, mutex **11838088**, caller absolute 6274355 (module_offset 2080051).
- Ftrace for the correct kernelTID 5075 (local38513), interval 29945442752000→29945608362000ns: state S/blocked **109.063ms**, wakeup at 29945551815000ns, then runnable while waiting for CPU **56.547ms**.
- Total off-CPU overlap within the publish gap was 168.427ms. Do not call the entire gap DDS publish blocking or pure CPU scheduling.

Installed Python3.12 headers were read, the caller was disassembled, and a helper was built only to read the layout (the interpreter was not patched). `/usr/bin/python3.12` is ELF EXEC; SHA256 `6aadb2fdb67d93edade833a074619e6be6b060d25ef47b0cebb6f0aa952bd410`. Main interpreter GIL mutex is 11838088; switch_mutex 11838176 is different. A helper in the next actual process confirmed the same addresses. The caller is immediately after a call to `pthread_cond_timedwait`; this is a **GIL acquire-condition wait**, not switch_mutex or a Fast DDS mutex. Raw `gil_identity.json`, `gil_identity.c`, and disassembly are reproducible; native events and scheduler segments are in `scheduler_startup_10_capture/`.

**Mechanism of the 187ms gap confirmed:** the main thread was in a GIL condition wait and, after waking, waited for CPU. It is not known which thread held the GIL during that 165ms, why the wait lasted that long, or the condwait deadline/clock at the time. Scheduler state alone does not mean the GIL was continuously held for 109ms, and the mutex owner cannot be inferred from the address. This mechanism is not attributed to historical 304.510ms/318.592ms or prearm 311.737ms because those runs lack matching captures.

## Reading the GIL owner without stopping the process

LayoutV2 diagnostic helper and read-only `/proc/PID/mem` sampler were added; double-read `(locked,last_holder,switch_number)` before and after reading native_thread_id. Boot/start_ticks are checked; no ptrace-stop or change to global permissions/policy. Controlled offline fixture held the GIL in thread 38779: 65 samples consistently identified that thread, child exited 0. `gil_owner_fixture/result.json` is a tool validation, not ROS validation.

In actual zero-only `gil_01`, native GIL identity was written by the process itself; roles: main39115, writer39131, Gazebo clock callback39142, topology reader39147. 27202 raw snapshots; mean sampler cost 340028ns/max16.879ms. Two snapshots with native_tid0 were excluded from attribution; double-read does not make a snapshot evidence of continuous ownership.

Across 67 GIL waits ≥2ms, maximum 22.363385ms; 45 had consistent owner observations: clock callback 28, writer 13, main 4 (the sample may fall at the wait/return boundary). This is observed involvement of Python threads, **not identification of the owner during the 165ms in another run**. No wait >300ms or expiry observed. The actual run had 1334 final commands all zero, 0 arm, max lease 133.940ms; scheduler overruns0 and private-instance cleanup completed. Raw evidence `gil_capture/{owner_analysis.json,gil_owner_samples.jsonl,gil_sampler_summary.json,analysis.json}` and `gil_01/`.

Runtime/GIL, executor, or QoS was not changed. Further measurement direction is clear: capture the deadline/clock and actual owner if a long GIL wait recurs; only then select a change that addresses the specific contention. No evidence-supported runtime correction was made in this turn. **Gate1/B1b remains BLOCKED; SAC/long navigation/benchmark remain NOT RUN.** The shutdown blocker was separately resolved by 10/10 qualification; this does not relabel the other FAIL results.
