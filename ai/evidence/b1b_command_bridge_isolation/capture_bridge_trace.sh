#!/usr/bin/env bash
set -eo pipefail
umask 077
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source ../verification_artifacts/b1b_unblock_20261206/install/local_setup.bash
source ../bridge_diagnostic/install/local_setup.bash
BASE=$PWD/ai/evidence/b1b_command_bridge_isolation
OUT=$BASE/original_bridge_ust
mkdir "$OUT"
export PYTHONPATH="$PWD/ai/src:$PWD/../audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
export ROS_DOMAIN_ID=212 GZ_PARTITION=robot_aplus_qualification_original_bridge_ust
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export BRIDGE_TRACE_DIR="$OUT" ROBOT_APLUS_TRACE_MODE=expanded
unset ROS_STATIC_PEERS
session="aplus-command-bridge-ust-$$"
timeout 10s lttng create "$session" --output="$OUT/ctf"
trap 'timeout 10s lttng destroy "$session" >/dev/null 2>&1 || true' EXIT
timeout 10s lttng enable-channel --userspace --buffers-pid --subbuf-size=1M --num-subbuf=4 --session="$session" commands
timeout 10s lttng enable-event --userspace --channel=commands --session="$session" 'ros2:rcl_subscription_init,ros2:rclcpp_subscription_init,ros2:rclcpp_subscription_callback_added,ros2:rmw_take,ros2:rcl_take,ros2:rclcpp_take,ros2:callback_start,ros2:callback_end'
timeout 10s lttng add-context --userspace --channel=commands --session="$session" -t vpid -t vtid -t procname
timeout 10s lttng start "$session"
rc=0
timeout -k 6s -s INT 85s /usr/bin/python3 ai/scripts/verify_policy_navigation.py \
    --phase policy_readiness --algorithm sac \
    --checkpoint /mnt/c/Users/Viet.Nguyen.Van/projects/robot-aplus-week9-rl/results/sac/extended_seed0/final_model.zip \
    --expected-sha256 9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54 \
    --preflight ai/evidence/b1b_fault_closure/with_recovery/preflight/approved_policy_fixture.json \
    --output "$OUT" > "$OUT/probe.log" 2>&1 || rc=$?
printf '%s\n' "$rc" > "$OUT/probe_exit.txt"
timeout 10s lttng stop "$session"
timeout 10s lttng destroy "$session"
timeout 30s babeltrace --clock-offset 0 "$OUT/ctf" > "$OUT/ust.txt"
exit "$rc"
