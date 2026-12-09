# Stage C-SIM candidate metric definitions

**Finalized working protocol:** These definitions are used to calculate Stage C-SIM metrics according to ai/configs/stage_c/experiment_protocol.yaml, after the safety gate. They do not demonstrate that the official acceptance spec has been ratified.

## Episode outcomes and denominators

Each attempted run gets exactly one outcome: `success`, `collision`, `timeout`, `safety_abort`, or `infrastructure_failure`. Infrastructure failures remain in `attempted_episode_count` and have a separately reported attempted-run rate. They are excluded from `valid_episode_count` and navigation outcome denominators, and must never be silently deleted. A safety abort is a valid observed outcome, not an infrastructure failure.

`success_rate`, `collision_episode_rate`, `timeout_rate`, and `safety_abort_rate` divide their outcome count by valid episodes. A zero valid denominator yields `null`, not zero. The aggregator reports outcome counts and 95% Wilson score intervals for the outcome rates and infrastructure-failure attempted-run rate under the current working protocol. Collision episode rate is distinct from the total contact-event count.

## Time, path and SPL

- `elapsed_sim_s` and `time_to_goal_sim_s` use simulation time. Do not mix them with monotonic wall time. Goal time is recorded and averaged only for successful episodes.
- `path_length_m` is the length of the recorded ground-truth or selected pose trajectory. The chosen pose source and sampling/resampling method must be frozen in the approved protocol.
- `feasible_reference_path_m` must be a feasible route length that accounts for robot footprint and obstacles. A straight-line distance is not a substitute in obstacle-rich worlds.
- SPL per episode is `S_i * L_i / max(P_i, L_i)`, where success is 1 only for a declared successful outcome. Failures with a route reference contribute zero. Episodes without a feasible reference remain visible in valid counts but are excluded from SPL; the report includes SPL coverage and eligible count.
- Path mean includes valid episodes with recorded paths. Infrastructure failures are excluded; their incomplete records remain in attempted counts.

## Safety and infrastructure reporting

Report collision events, safety stops, velocity clamps, watchdog expirations, stale sensor events and rejected commands separately from episode outcome rates. A missing event counter is unknown, not zero: event_totals is null unless every attempted episode has that counter, while event_observed_subtotals and event_count_coverage expose partial evidence. An explicit recorded zero remains zero. Also preserve all attempts and traces. Classify simulator/ROS crashes as infrastructure failures only when supported by evidence; do not automatically turn them into policy collision or timeout outcomes.

## Coordinate frame

For the frozen v1 scenario manifest, start_pose and goal_pose are coordinates in the Gazebo world frame. The point-goal episode monitor compares them with Gazebo ground-truth world pose and rejects samples labelled with a different frame. The protocol episode.goal_frame must remain world unless the episode pipeline adds and tests an explicit transform.

## Statistical reporting in the current working protocol

The user-selected values are recorded in experiment_protocol.yaml: 300 held-out scenarios balanced 100 per category; 90 validation scenarios balanced 30 per category; an 80% overall success-rate point target with Wilson 95% intervals reported; paired method comparison uses scenario/layout- and seed-aware bootstrap. This is a working execution protocol, not proof that an external institutional acceptance contract has been recovered.

At an observed rate of 80%, Wilson 95% intervals have approximate half-width 4.5 percentage points at n=300 overall and 7.8 points at n=100 per category. Category results remain descriptive. A lower confidence bound of 80% is not the selected acceptance rule. Infrastructure failures remain visible in attempted counts and are excluded from navigation-outcome denominators as defined above.

New training runs are not required to report the current frozen checkpoint artifacts. Any claim about PPO/SAC algorithm populations requires independent training seeds; five is the selected practical floor, not a universal power guarantee. Reports must distinguish checkpoint-level findings from algorithm-level findings.
