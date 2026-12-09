#!/usr/bin/env bash
set -eo pipefail
umask 077
ROOT=/home/nvviet05/robot_aplus_ws/repo
BASE="$ROOT/ai/evidence/amcl_assisted_navigation_20261209"
RUN=ppo08_02
OUT="$BASE/$RUN"
test ! -e "$OUT"
cd "$ROOT"
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/verification_artifacts/stage_c_nav2_lifecycle_fix_20261207_01/install/local_setup.bash
source /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/local_setup.bash
export PYTHONPATH="$ROOT/ai/src:$ROOT/ai/scripts:/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
unset ROS_STATIC_PEERS ROBOT_APLUS_OWNER_IDENTITY ROBOT_APLUS_TRACE_PATH ROBOT_APLUS_GZ_TRACE_PATH ROBOT_APLUS_LIFECYCLE_TRACE_PATH
python3 ai/evidence/wsl_clock_rate_recovery_20261208/verify_clock_profile_v2.py "amcl_navigation_20261209_$RUN" > "$BASE/$RUN.clock_check.log"
python3 ai/evidence/amcl_assisted_navigation_20261208/audit_assisted_motion.py ai/evidence/amcl_assisted_navigation_20261209/zero_only_01 --baseline ai/evidence/amcl_assisted_navigation_20261209/zero_only_01 > "$BASE/$RUN.baseline_audit.log" 2>&1
ARGS=(python3 ai/scripts/verify_stage_c_navigation_prearm.py --manifest ai/evidence/sustained_sensor_health_20261208/physics2ms_candidate_manifest.yaml --scenario-id open-validation-00-00-physics2ms-candidate --output "$OUT" --benchmark-navigation --qualification-scan-hz 20 --amcl-goal-assistance-enabled --nav2-composed --nav2-params ai/configs/stage_c/nav2_params.amcl_candidate.yaml --algorithm ppo --checkpoint /mnt/c/Users/Viet.Nguyen.Van/projects/robot-aplus-week9-rl/results/ppo/extended_seed0/final_model.zip --expected-sha256 0c4f66119aa1ad32b08a89e192f206de455d395fc8a3a02cf201c4cb0ba420b5 --policy-max-linear-mps 0.02 --policy-max-angular-radps 0.04 --exercise-external-abort-guard --pulse-duration-s 0.8)
printf '%q ' "${ARGS[@]}" > "$BASE/$RUN.command.txt"
ros2 pkg prefix robot_aplus_simulation > "$BASE/$RUN.overlay.txt"
ros2 pkg prefix nav2_lifecycle_manager >> "$BASE/$RUN.overlay.txt"
ros2 pkg prefix ros_gz_bridge >> "$BASE/$RUN.overlay.txt"
set +e
timeout -s INT -k 12s 150s "${ARGS[@]}" > "$BASE/$RUN.console.log" 2>&1
RC=$?
set -e
printf '%s\n' "$RC" > "$BASE/$RUN.exit_code.txt"
printf 'run=%s exit_code=%s evidence=%s\n' "$RUN" "$RC" "$OUT"
exit "$RC"
