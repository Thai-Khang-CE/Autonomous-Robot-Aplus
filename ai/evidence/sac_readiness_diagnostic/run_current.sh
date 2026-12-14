#!/usr/bin/env bash
set -eo pipefail
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source ../verification_artifacts/shutdown_diag_20261206/install/local_setup.bash
source ../bridge_diagnostic/install/local_setup.bash
export PYTHONPATH="$PWD/ai/src:$PWD/../audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS AP_OWNER_MARKER ROBOT_APLUS_OWNER_IDENTITY APLUS_TAKE_DIAGNOSTIC APLUS_TAKE_LOG_DIR
RUN=$PWD/ai/evidence/sac_readiness_diagnostic/preflight_current
export ROS_DOMAIN_ID=216 GZ_PARTITION=robot_aplus_qualification_sac_ready_preflight_01
export BRIDGE_TRACE_DIR="$RUN" ROBOT_APLUS_TRACE_PATH="$RUN/supervisor.jsonl" ROBOT_APLUS_GZ_TRACE_PATH="$RUN/watchdog.jsonl" ROBOT_APLUS_TRACE_MODE=expanded
set +e
timeout -k 6s 90s /usr/bin/python3 ai/scripts/verify_policy_navigation.py --phase preflight --output "$RUN" > "$RUN/run.log" 2>&1
rc=$?
echo "$rc" > "$RUN/exit"
set -e
test "$rc" = 0
RUN=$PWD/ai/evidence/sac_readiness_diagnostic/worker_current
export ROS_DOMAIN_ID=217 GZ_PARTITION=robot_aplus_qualification_sac_ready_worker_01
export BRIDGE_TRACE_DIR="$RUN" ROBOT_APLUS_TRACE_PATH="$RUN/supervisor.jsonl" ROBOT_APLUS_GZ_TRACE_PATH="$RUN/watchdog.jsonl" ROBOT_APLUS_TRACE_MODE=expanded
timeout -k 6s 90s /usr/bin/python3 ai/scripts/verify_policy_navigation.py --phase policy_readiness --algorithm sac --checkpoint /mnt/c/Users/Viet.Nguyen.Van/projects/robot-aplus-week9-rl/results/sac/extended_seed0/final_model.zip --expected-sha256 9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54 --preflight "$PWD/ai/evidence/sac_readiness_diagnostic/preflight_current/approved_policy_fixture.json" --output "$RUN" > "$RUN/run.log" 2>&1
rc=$?
echo "$rc" > "$RUN/exit"
exit "$rc"
