#!/usr/bin/env bash
set -eo pipefail
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source ../verification_artifacts/shutdown_diag_20261206/install/local_setup.bash
source ../bridge_diagnostic/install/local_setup.bash
OUT=$PWD/ai/evidence/supervisor_publish_futex_capture/run_01
mkdir "$OUT"
export PYTHONPATH="$PWD/ai/src:$PWD/../audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=214 GZ_PARTITION=robot_aplus_qualification_publish_futex_capture_01
unset ROS_STATIC_PEERS AP_OWNER_MARKER ROBOT_APLUS_OWNER_IDENTITY
export BRIDGE_TRACE_DIR="$OUT" ROBOT_APLUS_TRACE_PATH="$OUT/supervisor.jsonl" ROBOT_APLUS_GZ_TRACE_PATH="$OUT/watchdog.jsonl" ROBOT_APLUS_TRACE_MODE=expanded
test "$(ros2 pkg prefix ros_gz_bridge)" = /home/nvviet05/robot_aplus_ws/bridge_diagnostic/install/ros_gz_bridge
/usr/bin/python3 ai/evidence/runtime_latency/resources.py "$OUT/resources.jsonl" &
sampler=$!
trap 'kill "$sampler" 2>/dev/null || true; wait "$sampler" 2>/dev/null || true' EXIT
timeout --preserve-status --signal=INT --kill-after=6s 120s /usr/bin/python3 ai/evidence/supervisor_publish_futex_capture/capture_publish.py "$OUT" > "$OUT/observer.log" 2>&1
