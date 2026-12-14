#!/usr/bin/env bash
set -eo pipefail
umask 077
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source ../verification_artifacts/b1b_unblock_20261206/install/local_setup.bash
source ../bridge_diagnostic/install/local_setup.bash
BASE=$PWD/ai/evidence/b1b_loopback_motion_qualification
stage=${1:?use preflight, moving_stop, sac or ppo}
test "$(ros2 pkg prefix ros_gz_bridge)" = /home/nvviet05/robot_aplus_ws/bridge_diagnostic/install/ros_gz_bridge
export PYTHONPATH="$PWD/ai/src:$PWD/../audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_STATIC_PEERS ROBOT_APLUS_OWNER_IDENTITY
export GZ_PARTITION=robot_aplus_qualification_loopback_motion_separated_$stage
OUT=$BASE/separated_traces/$stage
export BRIDGE_TRACE_DIR="$OUT" ROBOT_APLUS_TRACE_MODE=expanded
case "$stage" in
    preflight)
        export ROS_DOMAIN_ID=206
        args=(--phase preflight --verify-zero-arm --zero-arm-observation-seconds 1.0)
        ;;
    moving_stop)
        export ROS_DOMAIN_ID=207
        args=(--phase moving_stop --preflight "$BASE/separated_traces/preflight/approved_policy_fixture.json")
        test -f "$BASE/separated_traces/preflight/strict_pass.json"
        ;;
    sac|ppo)
        export ROS_DOMAIN_ID=208
        checkpoint_root=/mnt/c/Users/Viet.Nguyen.Van/projects/robot-aplus-week9-rl/results
        if [[ "$stage" == sac ]]; then
            expected=9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54
        else
            expected=0c4f66119aa1ad32b08a89e192f206de455d395fc8a3a02cf201c4cb0ba420b5
            test -f "$BASE/separated_traces/sac/strict_pass.json"
        fi
        test -f "$BASE/separated_traces/moving_stop/strict_pass.json"
        args=(--phase bounded_navigation --algorithm "$stage"
              --checkpoint "$checkpoint_root/$stage/extended_seed0/final_model.zip"
              --expected-sha256 "$expected"
              --preflight "$BASE/separated_traces/preflight/approved_policy_fixture.json")
        ;;
    *) exit 2 ;;
esac
mkdir "$OUT"
rc=0
timeout -k 6s -s INT 85s /usr/bin/python3 ai/scripts/verify_policy_navigation.py "${args[@]}" --output "$OUT" > "$OUT/probe.log" 2>&1 || rc=$?
printf '%s\n' "$rc" > "$OUT/probe_exit.txt"
test "$rc" -eq 0
if [[ "$stage" == preflight ]]; then
    /usr/bin/python3 ai/evidence/prearm_cooperative_server_stop/validate.py "$OUT" > "$OUT/validator.log" 2>&1
    cp "$OUT/validator.log" "$OUT/strict_pass.json"
else
    /usr/bin/python3 "$BASE/validate_separated_traces.py" "$OUT" > "$OUT/validator.log" 2>&1
    cp "$OUT/validator.log" "$OUT/strict_pass.json"
fi
cat "$OUT/strict_pass.json"
