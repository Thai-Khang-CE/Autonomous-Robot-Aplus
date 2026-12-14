#!/usr/bin/env bash
set -eo pipefail
umask 077
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/verification_artifacts/stage_c_nav2_lifecycle_fix_20261207_01/install/local_setup.bash
source /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/local_setup.bash
cd /home/nvviet05/robot_aplus_ws/repo
BASE="$PWD/ai/evidence/amcl_assisted_motion_20261208"
OUT="$BASE/moving_stop_01"
test ! -e "$OUT"
export PYTHONPATH="$PWD/ai/src:$PWD/ai/scripts:/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
unset ROS_STATIC_PEERS ROBOT_APLUS_OWNER_IDENTITY ROBOT_APLUS_TRACE_PATH ROBOT_APLUS_GZ_TRACE_PATH ROBOT_APLUS_LIFECYCLE_TRACE_PATH
ros2 pkg prefix robot_aplus_simulation > "$BASE/moving_stop_01.overlay.txt"
ros2 pkg prefix nav2_lifecycle_manager >> "$BASE/moving_stop_01.overlay.txt"
ros2 pkg prefix ros_gz_bridge >> "$BASE/moving_stop_01.overlay.txt"
python3 ai/evidence/wsl_clock_rate_recovery_20261208/verify_clock_profile_v2.py amcl_moving_stop_01 > "$BASE/moving_stop_01.clock_check.log"
args=(python3 ai/scripts/verify_stage_c_navigation_prearm.py --manifest ai/evidence/sustained_sensor_health_20261208/physics2ms_candidate_manifest.yaml --scenario-id open-validation-00-00-physics2ms-candidate --output "$OUT" --benchmark-navigation --exercise-external-abort-guard --qualification-scan-hz 20 --policy-max-linear-mps 0.02 --policy-max-angular-radps 0.04 --pulse-duration-s 0.5 --pulse-linear-mps 0.02 --pulse-angular-radps 0.04 --scheduled-stop --amcl-goal-assistance-enabled --nav2-composed --nav2-params ai/configs/stage_c/nav2_params.amcl_candidate.yaml)
printf '%q ' "${args[@]}" > "$BASE/moving_stop_01.command.txt"
set +e
timeout -s INT -k 12s 120s "${args[@]}" > "$BASE/moving_stop_01.console.log" 2>&1
rc=$?
printf '%s\n' "$rc" > "$BASE/moving_stop_01.exit_code.txt"
cat "$BASE/moving_stop_01.console.log"
exit "$rc"
