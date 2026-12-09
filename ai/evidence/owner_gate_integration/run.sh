#!/usr/bin/env bash
set -eo pipefail
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source install/setup.bash
source ../bridge_diagnostic/install/local_setup.bash
E=$PWD/ai/evidence/owner_gate_integration
RUN=$E/$1
mkdir "$RUN"
export PYTHONPATH="$PWD/ai/src:$PWD/../audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=$2 GZ_PARTITION=robot_aplus_qualification_latency_$1
export BRIDGE_TRACE_DIR=$RUN ROBOT_APLUS_TRACE_PATH=$RUN/supervisor.jsonl ROBOT_APLUS_GZ_TRACE_PATH=$RUN/watchdog.jsonl ROBOT_APLUS_TRACE_MODE=$1
test "$(ros2 pkg prefix ros_gz_bridge)" = /home/nvviet05/robot_aplus_ws/bridge_diagnostic/install/ros_gz_bridge
/usr/bin/python3 "$PWD/ai/evidence/runtime_latency/resources.py" "$RUN/resources.jsonl" &
sampler=$!
trap 'kill "$sampler" 2>/dev/null || true; wait "$sampler" 2>/dev/null || true' EXIT
# Baseline and expanded are no-arm instrumentation fixtures. Strict alone requests explicit zero-only arm.
flags=()
if [ "$1" = strict ]; then flags+=(--verify-zero-arm); fi
set +e
timeout -k 5s 85s /usr/bin/python3 ai/scripts/verify_policy_navigation.py --phase preflight "${flags[@]}" --output "$RUN" > "$RUN/probe.log" 2>&1
rc=$?
echo "$rc" > "$RUN/exit"
exit "$rc"
