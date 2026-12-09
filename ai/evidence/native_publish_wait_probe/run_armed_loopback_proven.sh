#!/usr/bin/env bash
set -eo pipefail
umask 077
series=${1:?use 01-03}
export APLUS_REPLAY_TRANSPORT=UDPv4
mode=${2:?use lean or legacy-sampler}
[[ "$series" =~ ^0[1-3]$ ]] && [[ "$mode" =~ ^(lean|legacy-sampler)$ ]] || exit 2
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source ../verification_artifacts/shutdown_diag_20261206/install/local_setup.bash
source ../bridge_diagnostic/install/local_setup.bash
BASE=$PWD/ai/evidence/native_publish_wait_probe
OUT=$BASE/loopback_armed_replay_${series}_${mode}
LOG=$BASE/observer_loopback_armed_replay_${series}_${mode}.log
test ! -e "$OUT"
test ! -e "$LOG"
mkdir "$OUT"
export PYTHONPATH="$PWD/ai/src:$PWD/../audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=$((214 + 10#$series))
export GZ_PARTITION=robot_aplus_qualification_native_loopback_armed_replay_${series}_${mode}
unset ROS_STATIC_PEERS AP_OWNER_MARKER ROBOT_APLUS_OWNER_IDENTITY
export BRIDGE_TRACE_DIR="$OUT" ROBOT_APLUS_TRACE_PATH="$OUT/supervisor.jsonl"
export ROBOT_APLUS_GZ_TRACE_PATH="$OUT/watchdog.jsonl" ROBOT_APLUS_TRACE_MODE=expanded
test "$(ros2 pkg prefix ros_gz_bridge)" = /home/nvviet05/robot_aplus_ws/bridge_diagnostic/install/ros_gz_bridge
test "$(sha256sum ../verification_artifacts/shutdown_diag_20261206/install/robot_aplus_simulation/lib/libcommand_watchdog.so | cut -d' ' -f1)" = 520ce83d922809871fd310513f133635a03364d169e6e356660a1e38a5254fcb
if [[ "$mode" == legacy-sampler ]]; then
    /usr/bin/python3 ai/evidence/runtime_latency/resources.py "$OUT/resources.jsonl" &
    sampler=$!
    trap 'kill "$sampler" 2>/dev/null || true; wait "$sampler" 2>/dev/null || true' EXIT
fi
set +e
timeout --preserve-status --signal=INT --kill-after=6s 85s /usr/bin/python3 "$BASE/capture_armed_loopback_proven.py" "$OUT" > "$LOG" 2>&1
rc=$?
printf 'observer_exit=%s\n' "$rc" > "$OUT/observer_exit_code.txt"
exit "$rc"
