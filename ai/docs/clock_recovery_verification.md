# B53–B55: clock recovery correction and verification

## Changes

- verify_policy_navigation.py waits for exactly one ROS/Gazebo clock source together with fresh scan/odom before running the worker; it rejects stale clock data from before launch. The DDS wait limit is 30 s because the first preflight FAIL resulted from checking endpoints too early. The FAIL log is retained.
- RosPolicyInputs directly monitors /world/aplus/clock through Gazebo Transport in the worker and supervisor. Backward or invalid ROS/Gazebo clock opens a new epoch: clear scan, odom, goal, TF; recovery requires three increasing ROS ticks. Missing/stale world clock or a publisher count other than 1 blocks arm. Downstream reset status also opens an epoch if it reaches ROS.
- The worker clears action history and the adapter clock when the epoch changes, and emits a zero candidate. The supervisor disarms when the epoch changes or there are multiple clock sources. The next arm must be explicit, with a safe downstream watchdog and fresh sensors after arm. Monotonic clock remains in use for expiry; simulation stamps are compared only with simulation stamps.
- The Gazebo subscription is unsubscribed on close. No changes to the policy → supervisor → /cmd_vel path, the independent watchdog or the 0,85 s stopping threshold.

| Check | Result | Evidence |
|---|---|---|
| Unit startup, reset, invalid, duplicate, pause, recovery | PASS | pytest_full_correct_env.log: 145/145 PASS |
| One clock source without motion | PASS | single_source2: one publisher, no backward clock |
| Two sources then back to one | PASS for fault detection | duplicate_monitored: two ROS/GZ publishers, 239 backward steps; trace ends with count 1; no /cmd_vel owner |
| World reset without motion | PASS for epoch detection | reset_clean: Gazebo clock 1.501 back to 0, epoch 0 to 1, no /cmd_vel owner |
| ROS/Gazebo supervisor preflight publishing only zero | PASS on rerun | preflight_retry: only the supervisor owns /cmd_vel, every received command equals 0, downstream stop event received, 360 finite beams |
| Preflight source check too early | Historical FAIL, corrected and rerun PASS | diagnostic_failures/preflight_final_run.log |
| ROS build | PASS | colcon_build.log: robot_aplus_description, robot_aplus_simulation |
| SAC motion/re-arm after reset in actual supervisor | NOT RUN | B51–B56 prohibits motion; arm has not been called after reset in the live fixture |

Actual commands: PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=ai/src:$PYTHONPATH /home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/bin/python -m pytest -q ai/tests; colcon --log-base /home/nvviet05/robot_aplus_ws/clock_recovery_evidence/colcon_log build --base-paths src --packages-select robot_aplus_description robot_aplus_simulation --build-base /home/nvviet05/robot_aplus_ws/clock_recovery_evidence/build --install-base /home/nvviet05/robot_aplus_ws/clock_recovery_evidence/install; python3 ai/scripts/trace_clock_prearm.py --output PATH --duplicate; python3 ai/scripts/trace_clock_prearm.py --output PATH --reset; python3 ai/scripts/verify_policy_navigation.py --phase preflight --output PATH. ROS/Gazebo commands use ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST, a separate ROS_DOMAIN_ID, GZ_PARTITION=robot_aplus_qualification_* and source ROS Jazzy/package install.

SHA256SUMS protects raw CSV/JSON/log. The pytest attempt using system Python combined with site-packages from a different environment FAIL due to NumPy/matplotlib and dependencies; its log is retained separately and is not used as the final regression result.
