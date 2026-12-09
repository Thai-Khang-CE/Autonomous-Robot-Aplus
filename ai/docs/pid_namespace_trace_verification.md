# PID/TID namespaces and ftrace

## Current update — actual supervisor mapping PASS

A private ftrace marker confirms local PID/TID34325 → trace TID672; boot/start_ticks match the actual supervisor,94481 scheduling events,0 overrun. Marker access for the regular user was checked before the simulator; there is no privileged marker in the production constructor. After capture, the exact private instance/bind was removed.1351 final commands zero,0 arm,0 expiry; native waits and runqueue were distinguished in a healthy run,315ms has not been reproduced. Historical mappings are valid only for their own lifecycle. [Measurements, raw evidence and limitations](runtime_prearm_stall_analysis.md). The sections below retain the history of attempts that had not mapped the actual supervisor.


Kernel tracing uses an ancestor PID namespace, while /proc in Ubuntu WSL displays the distro PID namespace. NStgid/NSpid in /proc contain only values visible from the current proc mount and do not provide kernel TID directly. Do not infer kernel TID by adding an offset.

## Controlled mapping PASS

A root private ftrace instance records trace_clock mono. The worker performs trace_marker in the thread itself, with content containing local_pid=679, local_tid=769. The kernel trace header records TID 18577. The script captures /proc/679/task/769/status and stat while the thread is still alive. NStgid=679, NSpid=769, namespace pid:[4026532398], start_ticks=1003890. The header and marker in the same event confirm that local thread 769 corresponds to kernel thread 18577.

After the marker, the sched_switch filter uses prev_pid/next_pid 18577, and sched_wakeup uses pid 18577. Raw mapping.trace has wakeup and switch-in for the exact 18577, distinct from local 769. The controlled worker sleeps for 3 s then exits; the status capture shows it was alive when the mapping was recorded. The mapping is valid only for that lifecycle; do not reuse the TID in another run.

The private instance, event filters and buffers were disabled and removed after capture. Global tracing was not modified. mapping_stats.txt saves per-CPU counters. The map_capture.py script and mappings.json retain the marker, status, stat and namespace.

## Supervisor and bridge mapping still BLOCKED

The strict run attempted to pass the trace_marker path to the supervisor and diagnostic bridge. The file had chmod 0666 but the parent tracefs directories did not allow regular-user traversal, so the supervisor raised PermissionError before creating the publisher. This is a failure of the diagnostic measurement in this run. The bridge could not open the marker, so there is no bridge mapping. There is no reliable kernel TID for the two target processes. The controlled worker filter was verified separately; do not use it to attribute supervisor scheduling.

After the failure, the marker was removed from the supervisor constructor. Strict was not rerun. The mapping files only demonstrate mapping through an event emitted by the controlled thread itself, and do not yet satisfy end-to-end supervisor/bridge mapping. Do not infer middleware, GIL or scheduling delay from this trace. Historical latency remains UNRESOLVED.
