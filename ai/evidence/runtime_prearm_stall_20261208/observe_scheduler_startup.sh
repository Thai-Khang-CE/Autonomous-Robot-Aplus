#!/usr/bin/env bash
set -eo pipefail
umask 077
ROOT=/home/nvviet05/robot_aplus_ws/repo
cd "$ROOT"
BASE="$ROOT/ai/evidence/runtime_prearm_stall_20261208"
label="${1:?scheduler_startup_01 etc}"
case "$label" in scheduler_startup_[0-9][0-9]) ;; *) exit 2 ;; esac
phase=ppo
case "$phase" in ppo|sac) ;; *) exit 2 ;; esac
OUT="$BASE/$label"
test ! -e "$OUT"
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/setup.bash
export PYTHONPATH="$ROOT/ai/src:/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$ROOT/ai/scripts:/opt/ros/jazzy/lib/python3.12/site-packages:/opt/ros/jazzy/opt/gz_sim_vendor/lib/python:/opt/ros/jazzy/opt/sdformat_vendor/lib/python:/opt/ros/jazzy/opt/gz_transport_vendor/lib/python:/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python:/opt/ros/jazzy/opt/gz_math_vendor/lib/python"

export PYTHONPATH="$BASE/scheduler_diagnostic:$PYTHONPATH"
unset ROS_STATIC_PEERS ROBOT_APLUS_OWNER_IDENTITY ROBOT_APLUS_TRACE_PATH ROBOT_APLUS_GZ_TRACE_PATH ROBOT_APLUS_LIFECYCLE_TRACE_PATH
args=(/usr/bin/python3 "$BASE/observe_scheduler_startup.py" --manifest ai/configs/stage_c/scenario_manifest.generated.yaml --scenario-id open-validation-00-00 --output "$OUT" --benchmark-navigation --exercise-external-abort-guard --qualification-scan-hz 20)

if [[ "$phase" == ppo ]]; then
  sha=0c4f66119aa1ad32b08a89e192f206de455d395fc8a3a02cf201c4cb0ba420b5
else
  sha=9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54
fi
args+=(--algorithm "$phase" --checkpoint "/mnt/c/Users/Viet.Nguyen.Van/projects/robot-aplus-week9-rl/results/$phase/extended_seed0/final_model.zip" --expected-sha256 "$sha" --pulse-duration-s 0.8 --policy-max-linear-mps 0.02 --policy-max-angular-radps 0.04)
printf '%q ' "${args[@]}" > "$BASE/${label}.command.txt"
ros2 pkg prefix robot_aplus_simulation > "$BASE/${label}.overlay.txt"
ros2 pkg prefix ros_gz_bridge >> "$BASE/${label}.overlay.txt"
set +e
timeout -s INT -k 12s 120s "${args[@]}" > "$BASE/${label}.console.log" 2>&1
rc=$?
set -e
printf '%s\n' "$rc" > "$BASE/${label}.exit_code.txt"
echo "phase=$phase exit_code=$rc evidence=$OUT"
exit "$rc"







