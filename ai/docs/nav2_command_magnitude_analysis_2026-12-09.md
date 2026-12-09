# Nav2 command magnitude analysis — 2026-12-09

## Conclusion

Validation episode `open-validation-00-06` produced small Nav2 commands and the robot travelled only approximately 0,866 m within the 120 simulation-second window; the goal remained 5,356 m away, so the episode **was unsuccessful**. The mean command at the Nav2 candidate interface was 0,007220 m/s, while the configured limit was 0,070 m/s.

The evidence shows that the magnitude was already low at `/cmd_vel_nav_candidate`, before the supervisor; the adapter rejected no command before watchdog timeout. However, raw outputs at the three stages `controller_server → velocity_smoother → collision_monitor` were not recorded separately, so the exact Nav2 component responsible for the small commands cannot yet be determined. The root cause is **UNDETERMINED**.

The `delivery_margin_candidate` configuration changes only `velocity_timeout` from 0,3 → 0,2 simulation seconds. This change does not reduce the continuous velocity limit, and there is currently no evidence that it caused or corrected the low speed.

## Scope and episode status

This is a read-only post-run analysis of an existing raw validation run. No simulation or test was run, no source/config was edited, and the held-out plan/evidence was not changed.

- Scenario: `open-validation-00-06`.
- Runtime controller: `nav2_mppi_controller::MPPIController`.
- Raw result: `FAIL`; the episode did not reach the goal.
- Watchdog terminal event: `episode_timeout`, sequence 11400, epoch 0, boot ID `52dd9e54-ea03-480f-b64d-38c797ce6fe3`, monotonic 82418.666241757 s, simulation 127.948 s.
- The verifier's result JSON records `downstream episode timeout did not match the measured 120 s contract`. This analysis does not change FAIL to PASS.
- GT trajectory: sim 7.978–127.938 s; goal distance 6.161169 → 5.355502 m; path length 0.865670 m. Goal tolerance is 0.25 m, so the episode did not complete.
- `nav2_runtime.json` records map server, AMCL, controller, planner, behavior server, BT navigator, velocity smoother and collision monitor all active.

The main command measurement window ends at the watchdog event and excludes commands after timeout. The means are **sample means**, not time-weighted means.

## Command magnitude and sample handling

| Observation | Metric |
|---|---:|
| Unique candidate sequences before terminal | 5.472 |
| Commands accepted by the adapter before terminal | 5.472 |
| Commands rejected by the adapter before terminal | 0 |
| `deferred` rows due to a future source stamp | 6; the same sequence was subsequently accepted and is not counted twice in the statistics |
| Candidate commands after watchdog timeout | 28, recorded as `accepted` by the observer; excluded from performance statistics |
| Candidate linear x before terminal | mean 0.007220 m/s; min 0.000135; max 0.009633 |
| Candidate angular z before terminal | mean abs 0.001332 rad/s; min −0.005803; max 0.005951 |
| Candidate samples with linear/angular exactly 0 before terminal | 0/5472 |
| Candidate sample window | sim 8.002–127.928 s; monotonic 82136.700874179–82418.630399522 s |
| GT path speed during the episode | 0.865670 m / 119.960 s = 0.007216 m/s |
| `/cmd_vel` before terminal | 5.697 samples; 58 zero samples, 5.639 nonzero |
| `/cmd_vel` after terminal | 70 samples; all 70 zero |

The 28 post-terminal candidates belong to sim 127.962–128.583 s. They are excluded from episode performance; although the adapter recorded them as accepted, the final `/cmd_vel` trace contains 70 zero samples after terminal. This shows that the downstream watchdog held the output at zero, but candidate acceptance after terminal is a separate signal to retain in the safety review.

The `deferred` rows are intermediate logs for the same sequence while waiting for the ROS clock to confirm a future source stamp; they are paired with the corresponding sequence resolution. The statistics therefore use the final sequence before terminal and do not count a `deferred` row as an additional command.

## Configuration and version

| Component | Runtime/config |
|---|---|
| MPPI linear limit | `vx_min=0.0`, `vx_max=0.07 m/s`, `vx_std=0.02` |
| MPPI angular limit | `wz_max=0.15 rad/s`, `wz_std=0.04` |
| MPPI acceleration | `ax_max=0.12 m/s²`, `az_max=0.6 rad/s²` |
| Velocity smoother | 20 Hz; OPEN_LOOP; max velocity [0.07, 0, 0.15]; max accel [0.12, 0, 0.6] |
| Collision monitor | input `cmd_vel_smoothed`; output `/cmd_vel_nav_candidate`; source timeout 1.0 s |
| Candidate timeout differing from baseline | 0.3 → 0.2 simulation seconds |
| ROS 2 Jazzy Nav2 MPPI | 1.3.14 |
| ROS 2 Jazzy Nav2 RPP | 1.3.14 |
| ROS 2 Jazzy velocity smoother | 1.3.14 |

The mean candidate is approximately 10,3% of the MPPI limit; the maximum is approximately 13,8%. The `/cmd_vel` output has a sample mean of 0.007138 m/s when retaining all zero samples before terminal, and 0.007212 m/s when considering only nonzero samples. Final commands have the same order of magnitude as Nav2 candidates; the files provide no IDs for exact pairing of individual Twist messages.

## MPPI versus RPP

The runtime YAML selects MPPI, not Regulated Pure Pursuit. RPP source therefore does not explain this run.

RPP 1.3.14 is considered as an architectural comparison: its code starts from `desired_linear_vel` and may then limit it according to curvature, costmap cost and distance to the goal before publishing a command. This describes RPP behavior but does not prove that any such limit acted in the MPPI episode.

In the MPPI configuration, `vx_max=0.07` sets only a ceiling; it does not guarantee that the controller chooses a velocity near the ceiling. The raw run did not save controller output, smoother output or optimizer/critic score details, so there is no evidence yet to attribute the low speed to sampling, critic weights, costmap or a specific limiter.

## Cause assessment

**Confirmed**

1. At the `/cmd_vel_nav_candidate` interface, linear x commands already had a mean of approximately 0,00722 m/s.
2. The adapter did not reject candidates before watchdog timeout.
3. Final `/cmd_vel` commands had a similar sample mean; there is no evidence that the supervisor reduced all commands from 0.07 to 0.007 m/s.
4. After watchdog timeout, all final command samples were zero.
5. The runtime selected MPPI; RPP was not active.

**Undetermined**

There are no separate traces at raw MPPI output, smoother input/output and collision-monitor input/output. The current conclusion is therefore limited to commands already being small at the candidate boundary; MPPI optimization, velocity smoothing, collision-monitor regulation and path/costmap input data cannot yet be distinguished. Do not infer the cause from the absence of supervisor rejection.

## Next checks before tuning

On the **validation split**, retain the limits and record the stages simultaneously:

1. Raw `controller_server` output.
2. `cmd_vel_smoothed` output.
3. Collision monitor `/cmd_vel_nav_candidate` output.
4. Supervisor candidate decision and final `/cmd_vel`.
5. Nav2 global/local plan, current pose, goal vector, costmap clearance and MPPI trajectory diagnostics if they can be collected without significantly changing timing.

Record monotonic receipt time, ROS/simulation source stamp, epoch and process identity. Do not pair Twist messages by zero/nonzero payload because they have no message ID; use timestamps/windows and describe pairing error. Find the first stage at which magnitude drops clearly before designing a single-parameter adjustment experiment.

Any controller-change experiment must use validation scenarios and a new benchmark freeze; do not tune on held-out. Map/localization information asymmetry must be disclosed when comparing Nav2 with PPO/SAC. This report does not rerun held-out, edit the plan or draw benchmark conclusions.

## Provenance

SHA-256 hashes of the configuration, runtime snapshot and raw evidence are recorded in the derivative JSON `command_magnitude_analysis.json` in the same directory. The background report is `ai/docs/nav2_delivery_margin_verification_2026-12-09.md`.
