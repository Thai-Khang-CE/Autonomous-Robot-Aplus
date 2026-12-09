#!/usr/bin/env bash
set -eo pipefail
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source install/setup.bash
source ../bridge_diagnostic/install/local_setup.bash
E=$PWD/ai/evidence/supervisor_candidate_recovery
RUN=$E/$1
mkdir "$RUN"
export PYTHONPATH="$PWD/ai/src:$PWD/../audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=$2 GZ_PARTITION=robot_aplus_qualification_candidate_recovery_$1
export APLUS_TAKE_DIAGNOSTIC=1 APLUS_TAKE_LOG_DIR=/home/nvviet05/robot_aplus_ws/repo/ai/evidence/supervisor_candidate_recovery
export PYTHONPATH=/home/nvviet05/robot_aplus_ws/repo/ai/evidence/supervisor_candidate_recovery/diagnostic:$PYTHONPATH
unset AP_OWNER_MARKER ROS_STATIC_PEERS ROBOT_APLUS_OWNER_IDENTITY
export BRIDGE_TRACE_DIR=$RUN ROBOT_APLUS_TRACE_PATH=$RUN/supervisor.jsonl ROBOT_APLUS_GZ_TRACE_PATH=$RUN/watchdog.jsonl ROBOT_APLUS_TRACE_MODE=expanded
test "$(ros2 pkg prefix ros_gz_bridge)" = /home/nvviet05/robot_aplus_ws/bridge_diagnostic/install/ros_gz_bridge
/usr/bin/python3 ai/evidence/runtime_latency/resources.py "$RUN/resources.jsonl" &
sampler=$!
trap 'kill "$sampler" 2>/dev/null || true; wait "$sampler" 2>/dev/null || true' EXIT
set +e
timeout -k 5s 85s /usr/bin/python3 ai/scripts/verify_policy_navigation.py --phase policy_readiness --algorithm sac --checkpoint /mnt/c/Users/Viet.Nguyen.Van/projects/robot-aplus-week9-rl/results/sac/extended_seed0/final_model.zip --expected-sha256 9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54 --preflight /home/nvviet05/robot_aplus_ws/repo/ai/evidence/supervisor_candidate_recovery/zero_decision_trace_01/approved_policy_fixture.json --output "$RUN" > "$RUN/probe.log" 2>&1
rc=$?
echo "$rc" > "$RUN/exit"
exit "$rc"
