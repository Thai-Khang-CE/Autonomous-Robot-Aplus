#!/usr/bin/env bash
set -eo pipefail
umask 077
ROOT=/home/nvviet05/robot_aplus_ws/repo
cd "$ROOT"
OUT="$ROOT/ai/evidence/b1b_fault_closure_current_20261208/abort_path_diagnosis/sensor_loss_01"
test ! -e "$OUT"
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/setup.bash
source /home/nvviet05/robot_aplus_ws/bridge_diagnostic/install/setup.bash
export PYTHONPATH="$ROOT/ai/src:/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$ROOT/ai/scripts:/opt/ros/jazzy/lib/python3.12/site-packages:/opt/ros/jazzy/opt/gz_sim_vendor/lib/python:/opt/ros/jazzy/opt/sdformat_vendor/lib/python:/opt/ros/jazzy/opt/gz_transport_vendor/lib/python:/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python:/opt/ros/jazzy/opt/gz_math_vendor/lib/python"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=225 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_STATIC_PEERS ROBOT_APLUS_OWNER_IDENTITY
export GZ_PARTITION=robot_aplus_qualification_scheduled_abort_sensor_loss_01
export BRIDGE_TRACE_DIR="$OUT" ROBOT_APLUS_TRACE_MODE=expanded
mkdir "$OUT"
args=(/usr/bin/python3 ai/scripts/verify_policy_navigation.py --phase sensor_loss --algorithm ppo --checkpoint /mnt/c/Users/Viet.Nguyen.Van/projects/robot-aplus-week9-rl/results/ppo/extended_seed0/final_model.zip --expected-sha256 0c4f66119aa1ad32b08a89e192f206de455d395fc8a3a02cf201c4cb0ba420b5 --preflight "/home/nvviet05/robot_aplus_ws/repo/ai/evidence/b1b_fault_closure_current_20261208/abort_path_diagnosis/zero_scheduled_abort_01/approved_policy_fixture.json" --output "$OUT")
printf '%q ' "${args[@]}" > "$OUT/run_command.txt"
set +e
timeout -k 6s -s INT 85s "${args[@]}" > "$OUT/probe.log" 2>&1
rc=$?
set -e
printf '%s\n' "$rc" > "$OUT/probe_exit.txt"
if [[ "$rc" != 0 ]]; then exit "$rc"; fi
/usr/bin/python3 "$ROOT/ai/evidence/b1b_fault_closure_current_20261208/abort_path_diagnosis/validate_scheduled_fault.py" "$OUT" > "$OUT/validator.log" 2>&1
cat "$OUT/validator.log"
