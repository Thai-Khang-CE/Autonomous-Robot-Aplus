# B62: Clock Epoch & Re-arm gate decision

**DO NOT ACCEPT the re-arm gate; stop before SAC motion.** No nonzero commands may be published in this round.

| Requirement | Status | Evidence |
|---|---|---|
| One sim clock source in the fixture | PASS | /world/aplus/clock and ROS /clock each have 1 publisher; GZ_TO_ROS bridge |
| World reset changes the epoch | PASS | reset all and time_only return Gazebo clock to 0; epoch increases even when the ROS subscriber does not see the backward step |
| Actual supervisor rejects arm immediately after reset | PASS | trace_ready: arm epoch 0 accepted=True, after reset epoch 2 accepted=False, clock_pending=True, has_inputs=False |
| No nonzero commands published | PASS in the fixture with supervisor | final_commands.csv: 30 commands, all zero; independent reset trace has no /cmd_vel owner |
| Clear stale scan/odom/TF/goal | PASS unit; direct ROS checks incomplete | test_clock_epoch.py; supervisor log has_inputs=False after reset |
| Stale candidate rejected after valid re-arm | NOT RUN | No valid re-arm after reset to check stale DDS |
| Valid re-arm with actual supervisor in the new epoch | FAIL / BLOCKER | Gazebo watchdog status publisher 1 → 0 after both reset types; downstream cannot confirm safety |
| Clock rewind, pause/resume, stale DDS, bridge/worker restart | NOT RUN in this round | Stopped at the mandatory blocker; B51–B56 already has unit/duplicate-clock traces |
| Python regression | PASS | 145/145 pytest |
| ROS build | PASS | robot_aplus_description and robot_aplus_simulation built successfully |

Actual commands: PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=ai/src:$PYTHONPATH /home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/bin/python -m pytest -q ai/tests; colcon --log-base /home/nvviet05/robot_aplus_ws/clock_rearm_evidence/colcon_log build --base-paths src --packages-select robot_aplus_description robot_aplus_simulation --build-base /home/nvviet05/robot_aplus_ws/clock_rearm_evidence/build --install-base /home/nvviet05/robot_aplus_ws/clock_rearm_evidence/install; python3 ai/scripts/trace_clock_prearm.py --reset --output PATH; python3 ai/scripts/trace_clock_prearm.py --reset-time-only --output PATH; python3 ai/scripts/verify_clock_rearm.py --output PATH. ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST, a separate ROS_DOMAIN_ID and GZ_PARTITION=robot_aplus_qualification_* are set for each fixture.

Required steps before opening the gate: identify the robot and watchdog lifecycle during Gazebo world reset, design a reset/respawn procedure or downstream recovery with independent confirmation, then check re-arming with fresh scan, odom, TF, goal and candidate on the actual supervisor. Do not relax clock validation or the 0,85 s stop threshold. Do not push, merge, change main, Overleaf, checkpoints or run PPO/SAC.

## Git after verification

Branch feat/gazebo-policy-adapter; HEAD ac19312596b63a0e2b01876a0278751267a72133. No commit, push or merge was created in this round. State from git status --porcelain=v1:

    M .gitattributes
    M ai/scripts/trace_clock_prearm.py
    M ai/src/robot_aplus_rl/ros_command_supervisor.py
    ?? ai/docs/clock_epoch_integration.md
    ?? ai/docs/clock_rearm_acceptance.md
    ?? ai/docs/supervisor_rearm_verification.md
    ?? ai/evidence/clock_epoch_integration/
    ?? ai/scripts/verify_clock_rearm.py

git diff --check PASS; 49 evidence files match SHA256SUMS. No new checkpoints, Overleaf or binary files in the diff.
