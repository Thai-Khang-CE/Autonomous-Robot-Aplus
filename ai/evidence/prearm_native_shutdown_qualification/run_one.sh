#!/usr/bin/env bash
set -eo pipefail
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source ../verification_artifacts/shutdown_diag_20261206/install/local_setup.bash
source ../bridge_diagnostic/install/local_setup.bash
E=$PWD/ai/evidence/prearm_native_shutdown_qualification
RUN=$E/$1
mkdir "$RUN"
export PYTHONPATH="$PWD/ai/src:$PWD/../audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=$2 GZ_PARTITION=robot_aplus_qualification_native_batch_$1
unset AP_OWNER_MARKER ROS_STATIC_PEERS ROBOT_APLUS_OWNER_IDENTITY
export BRIDGE_TRACE_DIR=$RUN ROBOT_APLUS_TRACE_PATH=$RUN/supervisor.jsonl ROBOT_APLUS_GZ_TRACE_PATH=$RUN/watchdog.jsonl ROBOT_APLUS_TRACE_MODE=expanded
test "$(ros2 pkg prefix ros_gz_bridge)" = /home/nvviet05/robot_aplus_ws/bridge_diagnostic/install/ros_gz_bridge
/usr/bin/python3 ai/evidence/runtime_latency/resources.py "$RUN/resources.jsonl" &
sampler=$!
trap 'kill "$sampler" 2>/dev/null || true; wait "$sampler" 2>/dev/null || true' EXIT
set +e
timeout -k 5s 85s /usr/bin/python3 ai/scripts/verify_policy_navigation.py --phase preflight --verify-zero-arm --zero-arm-observation-seconds 1.0 --output "$RUN" > "$RUN/probe.log" 2>&1
rc=$?
echo "$rc" > "$RUN/exit"
exit "$rc"
