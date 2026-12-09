# Simulation stability gate decision (B69–B74)

**PASS for zero-only reset/re-arm verification after warm-up; SAC motion is not approved.** The nominal configuration completed 10/10 reset all and 10/10 reset time_only in independent Gazebo processes, with one clock source, no final nonzero commands, and no watchdog `simulator_stalled` during armed windows. Reset invalidates previous authorization; old data/TF/goal/candidates are not reused, and the real supervisor only re-arms after fresh watchdog and synchronized data. Fail-closed behavior when clock/topology is not ready was observed in `profile_probe4`; previous FAILs remain unchanged.

**Decision limits:** Gazebo/OGRE2 on llvmpipe still has startup stalls up to 1,0447 s before supervisor creation/arming; the safety procedure does not allow control authorization during that phase. Median RTF was 0,797; 20 short zero-only runs do not prove long-navigation performance or stopping from motion under every load. A 0,3214 s world-stats reception interval during runtime is not interpreted as a PreUpdate stall because simulation continued and the watchdog recorded no latch. The **300 ms** watchdog and **0,85 s** emergency-stop thresholds are unchanged. This cycle does not open the motion gate; separate review and approval are required before SAC testing.

| Check | Result | Evidence |
|---|---|---|
| Preserve working tree and historical FAILs | PASS, with stdout limitation stated in reset report | diff/tar outside repository, all old traces; `nominal_all_1_run.log` was overwritten but raw trace remains |
| Single clock source, separate PID, fresh watchdog | PASS 20/20 | `topology.json`, `resources.csv`, lifecycle log |
| Reset invalidates old arm/data, explicit re-arm, old candidates rejected | PASS 20/20 | `events.json`, supervisor logs, summaries |
| No nonzero ROS final commands | PASS 20/20 | `final_commands.csv`, `summary.json` |
| No PreUpdate stall while armed in nominal runs | PASS 20/20 | C++ `watchdog_health` logs, `analysis_metrics.json` |
| Completely stall-free startup | FAIL/limitation | `nominal_rerun_all_2/world_stats.csv`: 1,0447 s before arm |
| Pytest regression, ROS build | PASS | 149/149; 2 packages |
| Increased-load stress, motion, PPO/SAC, 0,85 s stopping | NOT RUN | Outside B69–B74 scope |

No push, merge, changes to `main`, checkpoints, historical evidence or Overleaf. This result only decides the B69–B74 zero-command gate. Detailed analysis and raw logs: `simulator_stability_analysis.md`, `simulator_resource_profile.md`, `reset_reliability_verification.md`, `../evidence/simulator_stability/`.
