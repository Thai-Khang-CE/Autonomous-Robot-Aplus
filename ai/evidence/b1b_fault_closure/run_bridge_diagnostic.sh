#!/usr/bin/env bash
set -eo pipefail
umask 077
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source ../verification_artifacts/b1b_unblock_20261206/install/local_setup.bash
source ../bridge_diagnostic/install/local_setup.bash
BASE=$PWD/ai/evidence/b1b_fault_closure
OUT=$BASE/bridge_worker_start_no_arm
mkdir "$OUT"
export PYTHONPATH="$PWD/ai/src:$PWD/../audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
export ROS_DOMAIN_ID=209 GZ_PARTITION=robot_aplus_qualification_bridge_worker_start_no_arm
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export BRIDGE_TRACE_DIR="$OUT" ROBOT_APLUS_TRACE_MODE=expanded
unset ROS_STATIC_PEERS
test "$(ros2 pkg prefix ros_gz_bridge)" = /home/nvviet05/robot_aplus_ws/bridge_diagnostic/install/ros_gz_bridge
test -x /tmp/aplus-unwind.Xd2vNL/usr/bin/eu-stack
test -f "$BASE/with_recovery/preflight/strict_pass.json"
rc=0
timeout -k 6s -s INT 95s /usr/bin/python3 "$BASE/capture_bridge_wait.py" "$OUT" "$BASE/with_recovery/preflight/approved_policy_fixture.json" > "$OUT/capture.log" 2>&1 || rc=$?
printf '%s\n' "$rc" > "$OUT/capture_exit.txt"
exit "$rc"
