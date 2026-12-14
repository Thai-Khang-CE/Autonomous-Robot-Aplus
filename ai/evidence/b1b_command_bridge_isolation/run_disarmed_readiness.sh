#!/usr/bin/env bash
set -eo pipefail
umask 077
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source ../verification_artifacts/b1b_unblock_20261206/install/local_setup.bash
source ../bridge_diagnostic/install/local_setup.bash
BASE=$PWD/ai/evidence/b1b_command_bridge_isolation
strict=$BASE/strict_qualification_fixture_scan
test "$(grep -c '"result": "PASS"' "$strict/outcomes.jsonl")" -eq 10
export PYTHONPATH="$PWD/ai/src:$PWD/../verification_artifacts/b1b_unblock_20261206/numpy_abi:$PWD/../audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_STATIC_PEERS ROBOT_APLUS_OWNER_IDENTITY ROBOT_APLUS_TRACE_PATH ROBOT_APLUS_GZ_TRACE_PATH
for algorithm in sac ppo; do
    if [[ "$algorithm" == sac ]]; then
        expected=9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54
        export ROS_DOMAIN_ID=181
    else
        expected=0c4f66119aa1ad32b08a89e192f206de455d395fc8a3a02cf201c4cb0ba420b5
        export ROS_DOMAIN_ID=182
    fi
    export GZ_PARTITION=robot_aplus_qualification_command_bridge_${algorithm}_disarmed
    OUT=$BASE/readiness_$algorithm
    mkdir "$OUT"
    export BRIDGE_TRACE_DIR="$OUT" ROBOT_APLUS_TRACE_MODE=expanded
    checkpoint=/mnt/c/Users/Viet.Nguyen.Van/projects/robot-aplus-week9-rl/results/$algorithm/extended_seed0/final_model.zip
    cmd=(timeout -k 6s -s INT 85s /usr/bin/python3 ai/scripts/verify_policy_navigation.py --phase policy_readiness --algorithm "$algorithm" --checkpoint "$checkpoint" --expected-sha256 "$expected" --preflight "$strict/run_10/approved_policy_fixture.json" --output "$OUT")
    printf '%q ' "${cmd[@]}" > "$OUT/command.txt"
    rc=0
    "${cmd[@]}" > "$OUT/probe.log" 2>&1 || rc=$?
    printf '%s\n' "$rc" > "$OUT/probe_exit.txt"
    test "$rc" -eq 0
    /usr/bin/python3 "$BASE/validate_disarmed.py" "$OUT" > "$OUT/validator.log" 2>&1
    cp "$OUT/validator.log" "$OUT/strict_pass.json"
    cat "$OUT/strict_pass.json"
done
