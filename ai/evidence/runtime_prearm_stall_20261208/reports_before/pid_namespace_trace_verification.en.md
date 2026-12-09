<!-- English translation; original record unchanged. Source: ai/evidence/runtime_prearm_stall_20261208/reports_before/pid_namespace_trace_verification.md; SHA256: 2f5473d853fd9e86ee5f08f3ede94ee488b73357e7e556f1b3e11dc55a06ff48 -->

# PID/TID namespaces and ftrace

Kernel tracing uses an ancestor PID namespace, while Ubuntu WSL /proc exposes the distribution namespace. NStgid/NSpid show only values visible from the current proc mount, not a direct kernel TID. Do not infer kernel TID by adding an offset.

## Controlled mapping PASS

A root-private ftrace instance recorded trace_clock mono. The worker emitted trace_marker from the actual thread with local_pid=679, local_tid=769. The kernel trace header recorded TID 18577. The script captured /proc/679/task/769/status and stat while the thread was alive. NStgid=679, NSpid=769, namespace pid:[4026532398], start_ticks=1003890. Header and marker in the same event establish local thread 769 → kernel thread 18577.

After the marker, sched_switch filtering used prev_pid/next_pid 18577 and sched_wakeup used pid 18577. Raw mapping.trace has wakeup and switch-in for the correct 18577, not local 769. The controlled worker slept 3 s then ended; status capture confirms it was alive when mapping was recorded. Mapping applies only to that lifecycle; do not reuse the TID for another run.

The private instance, event filters and buffers were disabled and removed after capture. Global tracing was unchanged. mapping_stats.txt retains per-CPU counters. map_capture.py and mappings.json retain the marker, status, stat and namespace.

## Supervisor and bridge mapping remains BLOCKED

The strict run attempted to pass a trace_marker path to the supervisor and diagnostic bridge. The file was chmod 0666, but parent tracefs directories did not permit normal-user traversal; the supervisor raised PermissionError before publisher creation. This is a diagnostic-measurement defect in this round. Bridge marker open also failed, so no bridge mapping exists. Neither target process has a trustworthy kernel TID. The controlled-worker filter was verified separately; it cannot establish supervisor scheduling.

After the failure, the marker was removed from the supervisor constructor. Strict preflight was not rerun. Mapping files establish only the controlled thread's self-generated-event technique, not end-to-end supervisor/bridge mapping. Do not infer middleware, GIL or scheduling delay from this trace. Historical latency remains UNRESOLVED.
