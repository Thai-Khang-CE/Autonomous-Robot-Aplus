# B36: safety fault injection and stop evidence

The limits used throughout were stop wall ≤0.85 s, residual translation ≤0.04 m, residual yaw ≤0.03 rad, and stable odom velocities ≤0.003 m/s and ≤0.005 rad/s for at least 0.2 s of active simulation time. The independent downstream watchdog keeps zero wheel targets after expiry or emergency stop. An external Gazebo emergency-stop process was scheduled outside policy inference for every moving trial.

| Injected fault | Gazebo stop (s) | Odom stop (s) | Residual Gazebo travel / yaw | Status |
|---|---:|---:|---:|---|
| PPO worker SIGSTOP, stale candidate | 0.190 | 0.232 | 0.001773 m / 0.003933 rad | PASS |
| SAC worker SIGSTOP, stale candidate | 0.059 | 0.011 | 0 m / 0 rad | PASS |
| PPO LaserScan bridge loss | 0.120 | 0.130 | 0.001033 m / 0.002344 rad | PASS |
| SAC emergency stop | 0.018 | 0.035 | 0.000040 m / 0.000134 rad | PASS |

The supervisor logs \`stale_command\`, \`stale_feedback\` or \`downstream_stop\` as applicable; watchdog statuses include \`leased\` and \`emergency_stop\`. All four had nonzero policy candidates, accepted commands, odom motion and Gazebo pose motion before the fault. Final odometry was zero. Source files are in [raw evidence](../evidence/controlled_navigation/).

**Mandatory gate failure:** \`ppo_nav1\`, the first expanded 0.8 s policy navigation window, failed the unchanged 0.85 s wall-stop assertion in \`verify_stopping\`. The watchdog switched from \`leased\` at wall 21931.732262 to \`qualification_boundary\` at 21931.752645, then to \`emergency_stop\` at 21932.702057. The watchdog's two-second arm lease began at 21929.747503, so its boundary stop coincided with lease expiry. The last odometry above the stop-speed threshold was wall 21931.749699; last nonzero accepted command was 21931.758204. The robot was stationary thereafter (watchdog pose x=0.015007 m, yaw=−0.034564 rad; zero wheel targets). The requested emergency-stop event arrived after the lease boundary, and the verifier rejected the run on wall latency. The failed run did not persist its precise trigger timestamp before asserting, so a more precise trigger-to-stop value cannot be reconstructed from the raw files. This is an instrumentation gap, not grounds to waive or change the limit.

**Decision:** FAIL for expanded navigation. All subsequent moving tests were stopped immediately, including the planned SAC 0.8 s window. The shorter smoke trials remain valid only within their measured window. A future stage must separate service-dispatch delay, watchdog lease expiry and physical stopping latency, persist fault timestamps even on failure, and pass the original bound before any expansion. No further motion was attempted after this FAIL.
