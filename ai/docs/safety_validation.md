# A03–A04 — Offline command limit and watchdog verification

`OfflinePolicyAdapter.tick` produces a data-only decision with a reason, output velocity, velocity decoded from the model and a clamped target when valid. The module does not depend on ROS. The first tick returns zero for arming. Subsequent ticks check clocks, scan/pose freshness and skew, frames, observations, clearance and actions.

## Rules and evidence

| Rule | Offline test result |
|---|---|
| 2D action `v=(a0+1)/2×0,35`, `ω=a1×1,5` after clipping to [−1,1]. | PASS. Tests boundary values, out-of-bound values and invalid action shape or dtype. Uses the same decoding function as the numerical environment. The original policy only moves forward. |
| Saturation according to Gazebo limits, v ≤0,25 m/s, ω within ±0,7 rad/s. | PASS. Tests cross-check defaults against DiffDrive Xacro and observe targets. Saturation after decoding was chosen instead of changing the trained action scale. |
| Maximum slew rate of 0,12 m/s² and 0,6 rad/s². | PASS. Tests ramp-up, deceleration, angular reversal and sim clock running faster than monotonic clock. Δt is capped at the minimum of sim delta, monotonic delta and 0,2 s. |
| Sample age limit of 0,3 s by both sim stamp and monotonic receipt, maximum scan/pose skew of 0,15 s. | PASS. Tests stale data, future timestamps, backward timestamps, NaN and timestamp skew. |
| Missing or invalid clock, pause or tick delayed by over 0,3 s, rewind. | PASS. Clock rewind keeps zero until a new adapter is created and the caller supplies data from the new episode. The watchdog needs to be invoked on a schedule independent of ROS sim time during the live stage. |
| Input loss, frame/scan error, NaN/Inf/invalid-shape action, policy exception, goal reached or low clearance. | PASS. Immediately returns (0,0) and resets the ramp. After a fault, recovery is possible on a new valid tick, except for rewind. Hard stop bypasses the software slew limit. |
| Obstacle between two policy directions. | PASS. The guard considers the minimum across the entire scan, including beams not used by the policy. The offline guard distance uses max(0,25 m, configured radius) plus `v×max_sample_age + v²/(2×a_max)` from the previous linear command. |

Default motor limits match Xacro. Timing and clearance thresholds are provisional values for offline tests. The guard distance is based on the previous command and lacks measured velocity, the actual footprint, rotation angle and servo latency. Do not use these values as a braking guarantee. When zero is returned, DiffDrive still has its own dynamics and ramp mechanism. Tests do not confirm physical stopping.

Synchronous inference can block the caller. Live integration needs an independent wall-time watchdog with a deadline and verified stopping authority even when the policy callback hangs, the ROS clock pauses or the bridge is lost. Publisher/MUX has not been implemented and the system has not been demonstrated to have only one command source. [Replay results](policy_runtime_verification.md) · [Stage A limitations](integration_readiness_report.md)
