#!/usr/bin/env bash
set -eo pipefail
umask 077
ROOT=/home/nvviet05/robot_aplus_ws/repo
cd "$ROOT"
BASE="$ROOT/ai/evidence/wsl_clock_rate_recovery_20261208"
run_name="${1:?unique zero run name required}"
[[ "$run_name" =~ ^qualified_zero_[0-9]{2}$ ]]
OUT="$BASE/$run_name"
test ! -e "$OUT"
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/setup.bash
export PYTHONPATH="$ROOT/ai/src:/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$ROOT/ai/scripts:/opt/ros/jazzy/lib/python3.12/site-packages:/opt/ros/jazzy/opt/gz_sim_vendor/lib/python:/opt/ros/jazzy/opt/sdformat_vendor/lib/python:/opt/ros/jazzy/opt/gz_transport_vendor/lib/python:/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python:/opt/ros/jazzy/opt/gz_math_vendor/lib/python"
unset ROS_STATIC_PEERS ROBOT_APLUS_OWNER_IDENTITY ROBOT_APLUS_TRACE_PATH ROBOT_APLUS_GZ_TRACE_PATH ROBOT_APLUS_LIFECYCLE_TRACE_PATH
args=(/usr/bin/python3 ai/scripts/verify_stage_c_navigation_prearm.py --manifest ai/configs/stage_c/scenario_manifest.generated.yaml --scenario-id open-validation-00-00 --output "$OUT" --benchmark-navigation --exercise-external-abort-guard --qualification-scan-hz 20)
printf '%q ' "${args[@]}" > "$OUT.command.txt"
ros2 pkg prefix robot_aplus_simulation > "$OUT.overlay.txt"
set +e
timeout -s INT -k 12s 120s "${args[@]}" > "$OUT.console.log" 2>&1
rc=$?
set -e
printf '%s\n' "$rc" > "$OUT.exit_code.txt"
echo "zero_run=$run_name exit_code=$rc evidence=$OUT"
exit "$rc"
