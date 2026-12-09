# Stage C-SIM: Recommended Evaluation Values

**Review date:** 2026-12-07
**Implementation decision:** The user asked to settle the values and continue Stage C-SIM. The values in the current protocol were selected for use in Gazebo, after each safety gate passes. The official school/project acceptance specification has not been verified; this is a user-directed working protocol, not an external certification. No physical hardware is to be controlled.
**Current status (2026-12-07):** The user settled on the values below for the Stage C-SIM working protocol and authorized Gazebo trials after each safety gate passes. These values have been recorded in `ai/configs/stage_c/experiment_protocol.yaml`. This is not the official school/project acceptance specification; the authoritative source remains unverified. Physical hardware is not authorized.

## Values fixed for the working protocol

| Parameter | Value fixed for the working protocol | Scope |
|---|---:|---|
| Held-out test set | **300 scenarios**: 100 open, 100 indoor, 100 narrow | Every method uses the same scenario ID list |
| Current success-rate target | **80% overall point estimate** | Report with a confidence interval; do not interpret as a true probability of ≥80% |
| PPO/SAC checkpoints | Evaluate the existing checkpoints first; for an algorithm-level comparison, use **5 independent training seeds per algorithm** | A single checkpoint supports conclusions only about that checkpoint |
| Primary evaluation runs | **1 run per scenario/checkpoint**, with a fixed and recorded inference mode | Use the same start, goal, world, and seed for Nav2/PPO/SAC |
| Goal tolerance | **0.25 m** from the base center to the goal point | Point-goal task; record final yaw but do not include it in the primary success criterion |
| Goal hold | **1.0 simulation second** continuously inside the goal region and stopped | v ≤ 0.003 m/s; ω ≤ 0.005 rad/s |
| Episode timeout | **120 simulation seconds**, equal across methods on the same scenario | Episode timeout uses simulation time; the safety watchdog uses a separate monotonic wall clock |
| Collision | Unexpected physical contact with an obstacle/wall, based on Gazebo contact/physics evidence | Exclude normal wheel/support contact with the ground; record contact counts separately |
| Rate reporting | Wilson 95% CI for each set's rate; stratified/cluster bootstrap for algorithm comparisons | Do not treat episodes repeated on the same layout as independent samples |

These values replace the earlier **150-scenario benchmark proposal (50 per category)** as a more precise but still bounded option for the capstone. The values have been applied to the execution protocol in `ai/configs/stage_c/experiment_protocol.yaml`; the template remains unapproved. The working protocol does not replace official acceptance criteria.

## Why choose 300 scenarios

For a success probability near 0.80 and a two-sided Wilson 95% interval:

| n | Successes at 80% | Wilson 95% CI | Approximate half-width |
|---:|---:|---:|---:|
| 50 (per category in the earlier proposal) | 40/50 | 0.670–0.888 | 10.9 percentage points |
| 100 (per category in the new proposal) | 80/100 | 0.711–0.867 | 7.8 percentage points |
| 300 (total, balanced across three categories) | 240/300 | 0.751–0.841 | 4.5 percentage points |

Therefore, **300 total / 100 per category** is a balanced choice: it gives an overall estimate with roughly ±4.5 percentage-point resolution around 80%; each category still has roughly ±7.8 points. Category-level results should be treated as diagnostic estimates, not evidence precise to ±5 points.

If the requirement is ±5 percentage points **for each category separately**, about **246 scenarios per category** are needed when the true rate is near 80% (738 total). This is a substantially larger workload. To guarantee a ±5-point half-width when the rate is unknown, the worst case p=0.5 requires about **381 samples per category** using a Wilson approximation. These figures assume independent Bernoulli samples; multiple starts/goals in one layout may be correlated. In that case, resampling/estimation must account for layouts or clusters, and the actual CI may be wider.

The 80% target in the handoff is a roadmap target that has not been approved. The recommendation is to keep it as an **overall point-estimate threshold** and always publish the CI. If the project owner wants to claim that the overall success probability is at least 80% with 95% confidence, the lower-bound interpretation must be approved separately. With a two-sided 95% Wilson CI and n=300, at least 254 successes (84.7%) are needed for the lower bound to exceed 80%; 240/300 is insufficient. Do not change the threshold after results have been seen.

## Seeds and PPO/SAC comparison

- **Evaluate existing artifacts:** run each checkpoint exactly once on the same 300 scenarios, then draw conclusions about those specific SHA-256-identified checkpoints. Do not call this a general algorithm comparison.
- **Compare algorithms:** propose **5 independent training seeds for PPO and 5 for SAC**, with each checkpoint evaluated on the same 300 test scenarios. Include 300 Nav2 runs on that same test list. The maximum workload is 3,300 episodes if all runs reach timeout: 1,500 PPO + 1,500 SAC + 300 Nav2, or an upper bound of 110 hours of simulation time at 120 s per episode. Evaluating one checkpoint per method requires 900 episodes, with an upper bound of 30 hours of simulation time. Wall-clock time also depends on RTF. This is a proposed future workload, not work already run or training that is authorized.
- Five seeds is a practical capstone choice, not a guaranteed statistical power level. Research on random seeds shows that sample size depends on effect size, variance, and Type I/II error; there is no universal seed count. If the thesis needs to claim a small difference, estimate variance on validation and perform a power analysis before fixing the seed count.
- Keep scenario pairing across Nav2/PPO/SAC. Report success rates and Wilson intervals per checkpoint; compare differences using bootstrap over scenarios/layouts and training seeds, and do not treat the full Cartesian product of seed × scenario as fully independent samples.
- Record whether policy inference is deterministic or stochastic and do not mix results from the two modes. If only one checkpoint is used, bootstrapping over scenarios does not add training-seed variation.

These recommendations align with reporting interval estimates, stratified bootstrap, and performance distributions as in RLiable; the random-seed paper emphasizes selecting sample size based on power/effect size rather than a rule such as “3 seeds is enough.” [Schwarzer et al., NeurIPS 2021](https://proceedings.neurips.cc/paper/2021/hash/f514cec81cb148559cf475e7426eed5e-Abstract.html), [Colas et al., How Many Random Seeds?](https://arxiv.org/abs/1806.08295).

## Goal, hold, and timeout

### Goal: 0.25 m radius

Use Euclidean distance between `base_footprint` and the goal ≤**0.25 m**. Nav2 Jazzy SimpleGoalChecker also uses 0.25 m as its default XY tolerance; this is a comparison reference and does not automatically become an official requirement. [Nav2 Jazzy SimpleGoalChecker](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/controller_server/controller_server_plugins/simple_goal_checker.html).

The current collision model has lower-deck bounds of ±0.17 m along X and ±0.12 m along Y, giving a corner radius of about **0.208 m**. The remaining collision primitives lie inside this envelope. This is derived from the prototype URDF, not measured physical hardware. Thus, 0.25 m is a point-goal tolerance checked against the model footprint; before freezing the protocol, confirm the footprint from collision geometry and the actual goal frame.

The policy observation is goal-relative point navigation, so the primary success criterion should be position. Record final yaw and yaw error for analysis. If the group decides this is a goal-pose task, change the criterion for **all three methods** before creating the held-out set; Nav2 currently defaults to a yaw tolerance of 0.25 rad, but a yaw requirement should not be applied to Nav2 alone without an equivalent rule for PPO/SAC.

### Hold: 1.0 simulation second and existing stop thresholds

Keep the robot within a 0.25 m radius for at least **1.0 simulation second**, while linear velocity is ≤0.003 m/s and angular velocity is ≤0.005 rad/s. These velocity thresholds were used in the B1b qualification; retaining them avoids creating a new Stage C stop criterion. At 50 Hz odometry, one second contains about 50 samples; at the 20 Hz LiDAR qualification rate, it contains 20 scan updates. Use ground-truth pose to confirm position and odometry to evaluate velocity; freshness and epoch validity are required. If the actual rate differs, count the hold duration using simulation time, not callback count.

### Timeout: 120 simulation seconds

The `aplus_indoor_world.sdf` floor is 12×10 m, with interior walls approximately at ±5 m in x and ±4 m in y, so the interior diagonal is about 12.8 m. At the current DiffDrive limit of 0.25 m/s, traversing the diagonal ideally takes 51.2 s before accounting for acceleration, turning, and obstacle avoidance. A timeout of **120 simulation seconds** provides more than twice the ideal diagonal traversal time and is more reasonable than 50 s in the toy-2D environment. Current Xacro DiffDrive limits are ±0.25 m/s and ±0.7 rad/s; accelerations are ±0.12 m/s² and ±0.6 rad/s². Do not use toy-2D limits of 0.35 m/s and 1.5 rad/s as Gazebo limits.

Before freezing, check that every reference route is feasible and run an authorized pilot to confirm that 120 s does not truncate a valid route. Do not increase the timeout after seeing held-out results. This timeout is only the episode budget; the watchdog remains at 300 ms, the emergency stop at 0.85 s, and all safety aborts remain as defined by the approved gate. Report simulation time and monotonic wall time separately.

## Collision and statistical methods

Gazebo provides a Contact system/sensor for retrieving physics contacts; use contact/ground-truth evidence rather than “LiDAR close to an obstacle” as a collision label. Define the filter in advance: unexpected contact between robot collision geometry and an obstacle/boundary is a collision; wheel/support contact with the ground is excluded; record total contact events and collision pairs separately. [Gazebo Harmonic Sensors: Contact sensor](https://gazebosim.org/docs/harmonic/sensors/).

Minimum reporting:
- SR, collision episode rate, timeout rate, safety-abort rate, and infrastructure failure rate with the correct denominators.
- Wilson 95% intervals for each checkpoint's rates; do not remove infrastructure failures from the count of attempted runs.
- For comparisons across checkpoints/layouts, use stratified/cluster bootstrap, paired scenario differences, and IQM/performance profiles where appropriate.
- Outcome counts, CI coverage, safety events, path length, SPL coverage, time-to-goal, and distributions by category.
- Distinguish “point estimate ≥80%” from “lower confidence bound ≥80%.”

NIST describes the Wilson score interval as a confidence-interval method for proportions; RLiable research recommends interval estimates and stratified bootstrap when aggregating multiple tasks/runs. [NIST Engineering Statistics Handbook — Proportions](https://www.itl.nist.gov/div898/handbook/prc/section2/prc241.htm), [RLiable paper](https://proceedings.neurips.cc/paper/2021/hash/f514cec81cb148559cf475e7426eed5e-Abstract.html).

## Comparison with similar benchmarks and studies

| Source | Reported protocol/values | Application to Aplus |
|---|---|---|
| [Habitat Challenge 2020](https://aihabitat.org/challenge/2020/) | Scores SPL; PointNav success requires the agent to call STOP within 0.36 m (2× agent radius); each submission is evaluated on 1,000–2,000 episodes within a 24-hour budget. | A reference for a broad benchmark, but Habitat uses embodied visual navigation and a different agent. 300 episodes suit a resource-bounded capstone benchmark, not a leaderboard-scale benchmark. The 0.36 m tolerance does not transfer directly to Aplus. |
| [Zhao et al., ICCV 2021](https://openaccess.thecvf.com/content/ICCV2021/papers/Zhao_The_Surprising_Effectiveness_of_Visual_Odometry_Techniques_for_Embodied_PointGoal_Navigation_ICCV_2021_paper.pdf) | Uses PointNav success within 0.36 m (2× agent radius), SPL, and SoftSPL; reports on a scene set not used during training. | Reinforces the need to define tolerance for the embodiment and report path efficiency as well. |
| [Huynh et al., Robotics 2026](https://www.mdpi.com/2218-6581/15/7/125) | PPO-LSTM/robust navigation in Gazebo and on a real robot; 5 training seeds and 10 evaluation trials per seed; reports success, path length, time-to-goal, collisions, and dispersion. | A close mobile-robot DRL reference: 5 seeds is a practical choice used in prior work, but does not prove sufficient power for every effect. Aplus's 300 unique scenarios exceed 10 trials/seed in episode count; the designs sample different sources of variation. |
| [ROSNavBench, Robotics 2026](https://www.mdpi.com/2218-6581/15/10/186) | Compares ROS 2/Nav2 planner-controller pairs in two controlled scenarios; corridor configurations run 3 times each in simulation and on hardware; records navigation time, path, safety, CPU/RAM. | A useful reference for the pipeline, paired start-goals, and resource metrics. Three corridor runs may not be enough to estimate SR across many obstacle layouts or a stochastic policy. |
| [A Simulation-Based Measurement Framework and Diagnostic Evidence, 2026](https://www.mdpi.com/2313-7673/11/12/873) | Reports 60 primary trials on one fixed course, split across four configurations; tracks goal, contact, clearance, corridor deviation, stall, and failure mode separately, with uncertainty. | Supports retaining trial-level data and analyzing multiple failure metrics. The course and objective differ from Aplus, so 60 is not a sample size to copy. |
| [RLiable, NeurIPS 2021](https://proceedings.neurips.cc/paper/2021/hash/f514cec81cb148559cf475e7426eed5e-Abstract.html) and [Colas et al. (2018)](https://arxiv.org/abs/1806.08295) | Recommend showing uncertainty with interval/stratified bootstrap; seed count depends on variance, effect size, and power. | Keep CIs and stratify by category/layout/seed; do not treat 5 seeds as a universal statistical guarantee. |
| [Jordan et al., ICML 2020](https://proceedings.mlr.press/v119/jordan20a.html) | Proposes evaluating RL while accounting for uncertainty, environment, and tuning cost; reporting only post-tuning results can be biased. | Freeze validation/test splits, disclose tuning effort, and keep held-out test data out of optimization. |

### Conclusions from the comparison

- **Keep 300 held-out scenarios (100 per category)** as the default proposed level for Aplus. This is a manageable internal benchmark workload and gives a useful overall CI; it is smaller than a Habitat-scale challenge and should not be used to claim high precision for each category.
- **Keep 5 training seeds** as a practical minimum for a PPO-vs-SAC algorithm comparison, with stratified/cluster bootstrap and clearly stated limitations. If only one PPO and one SAC checkpoint are available, report only those two artifacts. Do not treat 300 scenarios as a substitute for multiple training seeds.
- **Keep one run per scenario for the primary evaluation only if inference is fixed/deterministic.** If policy sampling is stochastic at runtime, lock the evaluation seed and add repeats to separate action variation from layout variation; do not pool those repeats as independent worlds.
- **Keep the 0.25 m goal tolerance.** PointNav literature uses both 0.2 m and 0.36 m depending on the benchmark/embodiment; Aplus's 0.25 m is close to Nav2's default XY tolerance and to the URDF-derived bounding radius, making it more reasonable than copying a Habitat threshold.
- **Keep 120 s as a proposed timeout, not a universally standardized literature value.** Some benchmarks limit steps/actions or total compute budget; other robot papers measure time-to-goal for their own worlds/tasks. Therefore, confirm 120 s in an authorized pilot before freezing the held-out protocol.
- A 1 s goal hold and B1b velocity thresholds are completion/stop conditions for Robot Aplus; they are not general rules for Habitat or other navigation benchmarks.

## Conditions for turning the proposal into a protocol

Before any Stage C motion benchmark:

1. The project owner confirms this is Stage C-SIM and approves the acceptance-spec version.
2. Approve the B1b gate and motion-pilot scope separately; this document does not open the gate by itself.
3. Freeze the world, collision filter, footprint, observation/action contract, checkpoint hashes, scenario manifest, inference mode, and timeout.
4. Run a small pilot under safety authorization to check feasibility/logging only; do not include it in the held-out set.
5. Freeze the test manifest and analysis rules before running the held-out set.

### Execution status

- Source research and CI calculations: **DONE in this document**.
- Official/approved Stage C protocol: **NOT DONE**.
- Additional template/code preparation: **NOT RUN for this task**.
- Stage C benchmark/motion/training: **NOT RUN; not authorized**.
- B1b blocker: this document neither changes nor claims to have cleared it.

## Repository sources reviewed

- `src/robot_aplus_description/urdf/mobile_robot.urdf.xacro`: prototype collision geometry.
- `src/robot_aplus_simulation/urdf/simulation.urdf.xacro`: DiffDrive limits, acceleration, and LiDAR.
- `src/robot_aplus_simulation/worlds/aplus_indoor_world.sdf`: world and wall dimensions.
- `ai/scripts/qualify_gazebo_stop.py`: existing stop thresholds (0.003 m/s, 0.005 rad/s), qualification dwell 0.20 s.
- `ai/configs/environment.yaml`: toy-2D values 0.35 m/s, 1.5 rad/s, 50 s; these are **not** Gazebo acceptance values.


## Research sources reviewed for this decision

- Habitat Challenge 2020 defines PointNav success at a 0,36 m radius (2 times the agent radius) and uses SPL. This is a metric/tolerance reference, not a sample size directly suitable for Robot Aplus: [Habitat Challenge 2020](https://aihabitat.org/challenge/2020/).
- Deep RL evaluation analyses warn that conclusions can change substantially when based on few runs; accordingly, report existing-checkpoint results separately from algorithm-level claims and retain statistical uncertainty: [Agarwal et al., Deep Reinforcement Learning at the Edge of the Statistical Precipice](https://proceedings.neurips.cc/paper/2021/hash/f514cec81cb148559cf475e7426eed5e-Abstract.html), [Colas et al., How Many Random Seeds?](https://arxiv.org/abs/1806.08295).
- The Wilson method is used for confidence intervals on binary rates; at n=300, the approximate margin is ±4,5 percentage points around p=0,8 if episodes are independent. Because episodes may share worlds/layouts, the protocol requires bootstrap over scenarios/layouts rather than treating runs within one layout as independent samples: [NIST Engineering Statistics Handbook — Wilson interval](https://www.itl.nist.gov/div898/handbook/prc/section2/prc241.htm).
- A 0,25 m tolerance is a decision specific to the Robot Aplus prototype, whose footprint radius is approximately 0,21 m, and the point-goal task; it is not transferred directly from Habitat. The 1,0 s goal hold and stopped thresholds come from the project safety protocol/state. The 120 s simulation timeout was selected to allow enough time for routes in the bounded indoor world; it does not change the 300 ms wall-time watchdog or 0,85 s emergency-stop criterion.
- 300 test scenarios (100/category) balance workload and overall precision; this is not the only “industry standard” number. Keep the 90 validation scenarios (30/category) separate for configuration/tuning; freeze the 300 test IDs before viewing test results. Five training seeds are a practical minimum for algorithm-comparison claims, not a guarantee of statistical power; if using only historical checkpoints, draw conclusions only about those artifacts.

## Addendum 2026-12-07 — Layout diversity QA before benchmarking

Static QA found repeated map geometry in the first manifest: 6 of 30 held-out layouts (open 10 unique, indoor 8, narrow 6). No validation tuning or held-out episode used that list. The generator was fixed to reject duplicate world hashes within the same split/category, and v2 replaced the earlier artifact before any episode was run.

Manifest v3 retained the choice of **300 test scenarios, 100/category**, but allocated 10 unique world layouts per category, with 10 start/goal scenarios per world. The 90 validation scenarios use 9 world layouts (3/category). All 39/39 SDFs, map/world hashes, package-share paths, and feasible route references PASS; see `stage_c_execution_status.md` and `evidence/stage_c_finalization_20261207_01/`. The cluster unit for bootstrap is `world_sha256`. With 10 world clusters per category, the sample count does not mean 100 independent worlds; category/generalization CIs must state this limitation.

The choice of 300 remains appropriate for capstone workload if the goal is an overall estimate with uncertainty, not leaderboard precision. A 2026 mobile-robot DRL study used 5 training seeds and 10 evaluation trials under its own conditions/worlds; ROSNavBench reports three runs for controlled corridor configurations; a recent safety-aware framework used 60 primary trials on a fixed course. These are different designs, not a universal standard N. They support repetition, trial-level record retention, and uncertainty analysis; they do not prove that 300 is sufficient for every claim. The project's official acceptance specification remains unverified.

The offline metrics module also has a paired success-rate-difference bootstrap function: compare shared scenario IDs, stratify the three categories, resample by world SHA-256, and report cluster counts plus excluded/disagreeing infrastructure pairs. Unit tests cover deterministic seeds, category/world mismatches, and insufficient world clusters. The protocol uses 10,000 resamples; intervals still require cautious interpretation with only 10 map clusters/category.


Manifest v2 was superseded before any evaluation: code review found file paths that did not follow the runner/launch package-share convention. Manifest v3 only changed the package artifact paths; geometry, scenario IDs/seeds, and the test design were frozen with the hashes in protocol v3. No tuning or held-out episode used v1/v2/v3.
