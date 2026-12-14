# B38–B39: emergency-stop latency analysis

## Previous evidence preserved

B1b run `ppo_nav1` remains **FAIL**; see [original stdout and CSV](../evidence/controlled_navigation/ppo_nav1.log) and [watchdog](../evidence/controlled_navigation/ppo_nav1/watchdog.log). The old harness's `bounded_navigation` branch only recorded `fault = monotonic()`, then passed through all three fault branches without sending any stop request. It subsequently measured latency from `fault` and failed the 0,85 s limit. This was an experiment-control defect, not evidence that the stop service was slow.

In the old log, the watchdog transitioned from its final `leased` at wall 21931.732262 to `qualification_boundary` at 21931.752645. Arm began at wall 21929.747503: a difference of 2,005142 s, matching the 2 s lease. The final odometry velocity above the stopped threshold was at wall 21931.749699. Status `emergency_stop` appeared only at wall 21932.702057, **after** the boundary by 0,949412 s; that was a fallback abort, not the initial stopping mechanism. Final position x≈0,015007 m, yaw≈−0,034564 rad; wheel targets were zero. The old run did not save the trigger time before the assertion, so exact trigger→stop latency cannot be recovered. Do not edit, delete or relabel this run's FAIL.

## Clocks and causality

Within the same WSL/Linux session, Python `time.monotonic()` and C++ `std::chrono::steady_clock` share the CLOCK_MONOTONIC domain. No-motion preflight recorded event ID `preflight-466`: trigger 662.147246747, watchdog receipt 662.147945, service acknowledgement 662.148562064 s. The relationship trigger ≤ receipt ≤ acknowledgement was checked by assertion, rather than inferred from ROS simulation timestamps. All cross-process latency comparisons use this wall monotonic clock. Simulation time is recorded separately from odometry and Gazebo status; it is not subtracted directly from wall time.

The event ID appears in trigger JSON, supervisor log (detected and zero published), Gazebo status (receipt monotonic), ROS accepted-command CSV and timeline. Timestamp “downstream first status sim” is the first status publication after service receipt, not an exact simulation-domain receipt time. Odometry and Gazebo pose independently confirm stopping. [New raw evidence](../evidence/stop_latency/) has a SHA-256 manifest.
