# Subscription and supervisor decision diagnostics in Stage B1b

Status: the approach has been discussed with ChatGPT through Chrome; new implementation and integration are NOT RUN. This is a technical review, not runtime PASS evidence or approval to enable motion. The B1b policy gate remains BLOCKED; Stage C has no official scope yet.

## Minimum scope

1. Separate fixture for each subscription, with no nonzero commands published. Record topic/type, object identity, PID/TID, boot ID, monotonic clock before the take step; record the exception and re-raise it unchanged. Do not modify the ROS installation. If an executor adapter is used for diagnostics, check compatibility with the existing rclpy version; do not add it to production merely to change the result.
2. GID from the graph only describes an observed endpoint; do not assume it is the source of the message causing the error. When message info or a unique match is missing, record UNOBSERVED/AMBIGUOUS.
3. Trace the candidate callback and supervisor tick: local sequence, candidate created/received time, epoch, arm state, TF, sensor source/receipt times, downstream status, exact reason and output. Take the snapshot from the exact feedback/decision used by production logic; do not call snapshot a second time to reconstruct state. The local sequence does not change Twist semantics and must not pretend to be an ID across the bridge.
4. The writer must not block the control path; record counters, drop/error, lifecycle completion and clock/boot provenance. Missing traces or unacceptable overhead keep the gate BLOCKED.
5. Offline fault injection must demonstrate that the correct subscription is identified, exceptions still propagate, cleanup remains fail-closed, and stale/previous-epoch state cannot arm. Catching the expected exception is diagnostic capture PASS, not runtime stability PASS.
6. Only after offline checks pass should an isolated zero-only integration be considered: valid owner, fresh clock/current epoch and downstream, explicit arm, all final commands/wheel targets zero, correlated stop, clean shutdown. Stop immediately at a mandatory failure; no automatic retry.

## Decision conditions

- Diagnostic capture PASS: complete trace, dropped=0, correct topic/type and actual state used, exception propagation preserved.
- Integration PASS: one arm, all zero, no watchdog fault during the required window, valid correlated stop and shutdown.
- DIAGNOSTIC CAPTURE PASS and INTEGRATION FAIL can occur together; do not combine the two results.
- Insufficient timestamp/source identity or callback-state: BLOCKED/UNOBSERVED.
- Retain the 300 ms watchdog and 0.85 s emergency-stop criterion. No SAC/PPO motion, training, changes to main, push/merge, Overleaf or checkpoints.

## Background evidence

See sac_motion_qualification.md and ai/evidence/b1b_motion_gate_2026-12-06/sac_08s_run1/offline_sac_evidence_audit.json. The old audit cannot be retroactively supplemented with a new snapshot. Historical failures remain UNRESOLVED.
