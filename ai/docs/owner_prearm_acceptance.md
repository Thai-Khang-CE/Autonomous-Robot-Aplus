# Owner identity and pre-arm decision

**Gate 1 BLOCKED.** The owner fixture verified the delayed metadata discovery mechanism and native GID, but the integrated preflight run was FAIL due to instrumentation permission before publisher creation. The proposed separate 10-run condition has not been met.

| Verification | Result |
|---|---|
| Preserve historical PASS/FAIL and working tree | PASS |
| Unknown node metadata reproduced, then became known with the same GID | PASS, 73,440 ms in the fixture |
| Native publisher GID matched the graph in a child known in advance | PASS |
| Unknown, rogue identity, incorrect count/GID/type/namespace | PASS offline reject tests |
| Stale PID start/boot and process no longer present | PASS reject tests |
| Endpoint lifecycle fixture | PASS, child exit recorded, integrated gate still requires child poll and start_ticks |
| Controlled local/kernel TID mapping | PASS, 769 -> 18577 |
| Supervisor/bridge actual mapping | BLOCKED, PermissionError at diagnostic marker |
| One experimental strict zero-only run | FAIL, no publisher created, timeout waiting for readiness |
| Fresh downstream + epoch + explicit arm in the new gate version | NOT RUN to a successful state |
| Final nonzero commands | None recorded. CSV has no command, supervisor trace is empty because the constructor failed |
| Pytest on the final code version | PASS, 157 tests, 1 matplotlib warning |
| Two ROS builds | PASS, exit 0 |
| py_compile and diff check | PASS, exit 0 |
| Qualification 10 runs, PPO/SAC, training, benchmark | NOT RUN |

## Run and environment

Evidence ai/evidence/owner_identity. graph_fixture.py uses isolated ROS_DOMAIN_ID 101 and ROS_AUTOMATIC_DISCOVERY_RANGE LOCALHOST. RMW rmw_fastrtps_cpp, Python 3.12.3, ROS Jazzy and Gazebo Harmonic. run.sh uses strict domain 102, partition robot_aplus_qualification_latency_strict, sources ROS/workspace/bridge diagnostic overlay. Only one strict run was executed. Script map_capture.py previously ran as root with the mapping output dir, without changing permissions for all of tracefs.

Raw evidence includes graph_snapshots.json, fixture_identity.json, fixture_result.json, strict/supervisor.log, probe.log, endpoint_samples.json, clock/scan/watchdog logs, mapping/mapping.trace, mappings.json and mapping_stats.txt. The native GID symbol error in the initial probe was fixed from librmw.so to librmw_implementation.so before the fixture. After the integrated failure, the diagnostic marker in the supervisor was removed. The final version ran 157 pytest, ROS builds, syntax/diff checks, but did not rerun Gazebo.

The identity file is a local record written by the child; the harness checks PID/boot/start time/GID and graph node metadata. It does not use an old file or an unknown name to pass. The identity file did not yet exist in the failed strict run because the constructor had not reached create_publisher. Therefore, fixture native GID PASS does not count as integrated preflight PASS.

## Limitations and Git status

Historical publish 318,592 ms and watchdog 304,510 ms remain UNRESOLVED. This diagnostic failure did not measure command timing or reset/re-arm. Watchdog 300 ms and stop 0,85 s remain unchanged. No commit was created because integrated verification was not complete. No push, merge, changes to main or Overleaf. Exact status and diff summary are in git-status.txt/git-diff-stat.txt, HEAD 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158, branch feat/gazebo-policy-adapter.

## Integrated owner gate re-verification

The current owner_gate_integration cycle is PASS. The real supervisor can initialize under user nvviet05, AP_OWNER_MARKER is not used by the constructor. Fixture duplicate/unknown/stale/dead-process reject PASS. One strict zero-only exit 0, endpoint native GID matches graph, owner metadata stable for 598,707 ms, explicit arm accepted at epoch 0 with source status age about 7,383 ms. Max lease age 145,170 ms, no expiry, all commands/targets zero. 157 pytest and two ROS builds, syntax/diff checks PASS. This is the current verification after the marker was removed. Historical integration PermissionError remains FAIL in the old evidence. See owner_gate_integration_verification.md and ai/evidence/owner_gate_integration. Ready for review of a separate qualification of 10 runs, motion has not been opened. Historical latency remains UNRESOLVED.
