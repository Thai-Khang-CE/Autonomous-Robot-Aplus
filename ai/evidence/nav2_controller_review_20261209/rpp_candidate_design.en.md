<!-- English translation; original record unchanged. Source: ai/evidence/nav2_controller_review_20261209/rpp_candidate_design.md; SHA256: 14604bcfaeaf348b9552056b058449d5f1cdec11d718169f52da6fc8856bd7f5 -->

# Nav2 RPP validation candidate — prospective design

## Decision

This is a **prospective validation-only** configuration using RPP as a separate classical baseline. It is **not** an MPPI fix or an adopted change, and it has not demonstrated goal reaching. No ROS, Gazebo or tests were run with this configuration.

The earlier MPPI run recorded low mean commands at `/cmd_vel_nav_candidate`, but controller, velocity-smoother and collision-monitor raw outputs were not observed separately. The internal Nav2 cause remains **UNRESOLVED**. RPP is proposed as another controller baseline for validation comparison, not to conceal or claim resolution of MPPI behavior.

## Candidate configuration

`rpp_candidate_params.yaml` copies `ai/configs/stage_c/nav2_params.delivery_margin_candidate.yaml`, then changes only controller plugin/parameters and goal tolerance.

- Controller: `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`, ROS Jazzy/Nav2 1.3.14.
- Global planning remains NavFn; map, AMCL, costmaps, BT, collision monitor, velocity smoother, route and other components retain the same configuration semantics.
- AMCL update thresholds remain `update_min_d=0.02 m`, `update_min_a=0.04 rad`; noise alpha parameters are unchanged.
- Smoother timeout remains 0.2 simulation seconds; limits remain `v≤0.07 m/s`, `|w|≤0.15 rad/s`, `a_linear≤0.12 m/s²`, `a_angular≤0.6 rad/s²`.
- Goal-checker xy tolerance is 0.25 m to match the episode criterion; yaw tolerance is unchanged.
- Command chain remains collision monitor → `/cmd_vel_nav_candidate` → supervisor → final `/cmd_vel` → downstream watchdog. No new command path or supervisor bypass is introduced.

Candidate SHA-256: `dff4bbf1d1b2a88a129a462215619adbfd34e3ab5285abbad7ffb8a4d10a6e13`. It exists only in the evidence directory; it does not change `ai/configs`, runtime source or frozen plan v7.

## RPP selection and speed bounds

RPP parameter names were checked against 30 declarations in the copied Nav2 1.3.14 `parameter_handler.cpp`; YAML parsing and source-key matching PASS.

- `desired_linear_vel=0.07` keeps desired speed within the candidate limit.
- `allow_reversing=false`; `use_rotate_to_heading=true`.
- `rotate_to_heading_angular_vel=0.15 rad/s`, `max_angular_accel=0.6 rad/s²`; heading-rotation threshold 0.785 rad.
- Curvature regulation uses `regulated_linear_scaling_min_radius=0.5 m` and `regulated_linear_scaling_min_speed=0.0`.
- Cost regulation and RPP collision detection remain enabled with Nav2 1.3.14 semantics; costmap/collision-monitor configuration outside RPP is unchanged.
- Approach scaling starts at 0.6 m with `min_approach_linear_velocity=0.0`.

Copied 1.3.14 source defines curvature regulation as follows: for curve radius `R < 0.5` m, curvature-constrained speed is `v_raw * R / 0.5`; for `R >= 0.5` m it does not reduce raw speed. With `v_raw = 0.07` m/s, `R = 0.25` m yields a 0.035 m/s curvature ceiling and `R = 0.5` m yields 0.07 m/s. Zero minimum regulated speed provides no positive floor that raises the command.

Implementation 1.3.14 takes the minimum of cost- and curvature-regulated speed, then the maximum with minimum regulated speed. With a zero minimum, that step cannot raise the command. The approach constraint returns `min(constrained_speed, scaled_approach_speed)`, so it also cannot raise constrained speed. RPP finally clamps linear speed between zero and `desired_linear_vel`. Smoother and supervisor limits remain external safeguards. This is static source analysis, not runtime evidence.

## Sources and compatibility scope

- Installed package: `ros-jazzy-nav2-regulated-pure-pursuit-controller 1.3.14-1noble.20261109.090520`.
- Matching copied 1.3.14 source in `ai/evidence/nav2_controller_review_20261209/`: `parameter_handler.cpp`, `regulated_pure_pursuit_controller.cpp`, `regulation_functions.hpp`.
- Only 1.3.14 source/package is used; no parameters are taken from Nav2 Rolling.
- Base delivery-margin candidate SHA: `d04148c6e66a107c56e7fbe0a12ff20ad455b111d4b425102a82ecb69b159071`.
- Semantic diff confirms all node/component configuration unchanged except the FollowPath plugin/parameter block and goal-checker xy tolerance .24 → .25. Planner remains NavFn, AMCL thresholds .02/.04, and smoother timeout/caps and the command safety chain are unchanged.

## Limits and prerequisites

1. The candidate has not been loaded or run. Runtime compatibility is checked only statically through package version, parameter source-key match and YAML parsing.
2. Evaluate only on validation scenarios. Do not tune/select using validation results and report them as held-out performance.
3. Adoption requires updating the working protocol, moving the file to a frozen configuration path and recording SHA/version/plugin/tolerance/AMCL/safety chain in an immutable experiment plan. C2 plan v7 and existing held-out evidence must remain unchanged.
4. Nav2 uses a map and AMCL; PPO/SAC have a different observation contract. Disclose this information asymmetry and consistently define goal criteria/AMCL configuration before a new benchmark.
5. If adopted as the held-out Nav2 baseline after validation, create a new freeze/plan before any held-out execution; do not backfill a changed configuration into an executed run or plan.
6. Make no goal-success, speed, collision, benchmark or release-readiness claim before runtime evidence is collected.
