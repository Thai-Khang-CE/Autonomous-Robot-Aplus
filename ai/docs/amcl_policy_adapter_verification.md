# AMCL localization adapter for policy — current verification

This is part of the existing B1b/Stage C-SIM integration. No held-out benchmark yet. Neural checkpoints and the 11D observation remain unchanged; the fixed map goal is transformed by SE(2) into odom using AMCL. Gazebo ground truth is used only for evaluation, not as inference input. The new information contract includes a map and must be disclosed in comparisons with odometry-only/Toy-2D.

## Why the contract needs to change and scope

Two odometry-only episodes of 120 simulation seconds on 2 ms physics were safe but TIMEOUT. At the internal goal flag, odom–GT position discrepancies were 0,431 m (SAC), 0,422 m (PPO), with GT still outside the 0,25 m radius. Do not count them as successes. Two separate short functional goal pilots reached the goal; they do not change the goals of the old episodes or benchmark set.

## Structure and fail-closed behavior

- `map_localization.py`: inverse SE(2), planar PSD/finite covariance, source/epoch/measurement age, sensor skew and motion bounds from actual filter correction.
- `ros_policy_inputs.py`: the same contract for worker and supervisor in two processes; opt-in disabled by default. AMCL TF postdated by 1 s is not treated as a fresh measurement. The correction cache retains a valid reference when TF history advances while stationary; it does not turn a new receipt into a new correction.
- Actual rclpy Jazzy returns a metadata dict **without publisher GID**. Do not patch ROS or infer GID from publisher count. A read-only C++ helper uses `rclcpp::MessageInfo` to obtain the actual GID, passing complete data and monotonic source time through a pipe with a bounded queue. The helper has no velocity publisher. Overflow, provenance/sequence/boot errors, helper death or heartbeat older than 300 ms invalidate input.
- Missing/invalid localization hard-disarms both the core and ROS arm session. Fresh localization returning does not auto-arm. Correction jump/source change/reset requires a new session.
- Retain watchdog 300 ms, abort heartbeat 250 ms, stop 0,85 s. The new covariance/correction limits are a candidate contract, not capstone certification.

## Evidence and preserved failures

Root: `ai/evidence/map_localization_adapter_20261208/`.

| Check | Result and meaning |
|---|---|
| `localized_zero_01` | FAIL before arm: missing constructor keyword; fixed and an actual ROS constructor test added |
| `localized_zero_02` | FAIL before arm: rclpy metadata dict has no GID attribute; watchdog held zero after supervisor exit |
| `actual_ros_dds_metadata.attempt2.json` | Informative FAIL: confirmed rclpy does not provide GID; a Python-only parser does not resolve identity |
| `cpp_monitor_dds_verification.v2.json` | PASS: GID matches the actual endpoint, C++ source time is within the Python MONOTONIC bracket/same boot; SIGSTOP helper detected as stale, cleanup complete |
| `localized_zero_03` | PASS: actual arm, 94 final zeros, GT drift/yaw 0, 132 continuous helper records, no writer drops |
| `localized_loss_01` | FAIL before arm: numerical pose replay valid but the endpoint graph at callback had not been recorded; cause not definitively attributed to DDS metadata |
| `localized_source_diagnostic_01` | FAIL before arm: no-motion-update ACK but **no pose reached the helper**; helper constructor-ready does not prove subscription matched. No motion, no arm bypass |
| `localized_loss_02` | PASS after waiting for actual subscription match/metadata before the single update: 96 final zeros; SIGSTOP to the correct owned AMCL container → hard-disarm 0,120194696 s; localization recovered but remained disarmed >350 ms; no auto-arm, GT drift/yaw 0 |

`localization_subscription_startup.json` records native matched counts and graph GID before the **single** update request. They only coordinate startup; arm still requires an actual fresh pose/TF/covariance in the correct epoch. Do not use ACK/counts as control authorization. No automatic request retry.

## Current regression

`regression_native_subscription/`: **632 pytest PASS** (37,67 s), compileall PASS, two ROS package builds PASS, `git diff --check` PASS, all exit 0. Used existing ROS Jazzy and Python/venv, without reinstalling. The Matplotlib Axes3D warning concerns an optional render module; tests still PASS. Logs, exact commands and separate exit codes are saved. Earlier 610/155 results are historical and do not replace this regression.

## Motion and limitations

`ai/evidence/amcl_assisted_motion_20261208/`: synthetic moving-stop 0,5 s / 0,02 m/s, 0,04 rad/s **PASS**, 9 final nonzero, GT drift 0,007020 m; stop GT 0,004569 s / odom 0,030314 s, below 0,85 s. SAC 0,8 s **PASS**, 11 final nonzero, GT drift 0,008959 m; stop GT 0,026283 s / odom 0,044296 s. Correlated request, independent abort, endpoint ownership, complete traces and continuous clock guard PASS. This is not yet goal completion.

PPO AMCL-assisted, longer runs and benchmark: no conclusion in this record; see the raw outcome created later. Do not substitute a module smoke test for actual policy acceptance. Historical 304,510 ms expiry, 318,592 ms publish and old rclpy RuntimeError remain UNRESOLVED per event; the new rclpy metadata error here is a different exception.

No commit/push/merge yet; retain the dirty working tree and every PASS/FAIL. These AMCL changes have not been frozen into the benchmark runtime manifest.

## Worker/supervisor ordering update

Run `amcl_assisted_motion_20261208/ppo08_01` FAIL before supervisor creation/arm. The native worker had 67 TF callbacks but 0 pose callbacks; the helper had matched the publisher after discovery, but stationary AMCL is not required to republish a correction pose. The harness waited for applied inference **before** creating the supervisor/updating no-motion: a startup dependency cycle. This was not a PPO inference crash or failed stop verification. Raw data and `ppo08_startup_analysis.json` remain unchanged.

The order was changed: world healthy → supervisor **disarmed** → endpoint ownership → both worker/supervisor report actual DDS match and stable metadata GID for ≥100 ms → **one** no-motion update → actual applied worker inference + actual supervisor readiness → explicit arm. The worker `input_readiness` service is diagnostic only, with no inference/publish/arm; matched counts are not treated as authorization. Added trace reason for worker localization.

`regression_worker_order/`: **633 pytest PASS**, compileall, 2 ROS builds, diff-check PASS. `localized_loss_03` PASS on this source: 102 final zero, GT drift/yaw 0, AMCL SIGSTOP → disarm 0,161747 s and no auto-arm after recovery. This is a new rerun, not an overwrite of failures.

`amcl_assisted_navigation_20261208/clock_record_collision.json`: initial wrapper FAIL before ROS/Gazebo due to a duplicate immutable clock label. Only the attempt name/clock label was fixed; no safety change or overwrite of old files. The motion rerun uses `_02` and is reported separately according to the actual outcome.
