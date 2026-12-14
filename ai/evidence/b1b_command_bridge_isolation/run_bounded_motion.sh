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
test -f "$BASE/readiness_sac/strict_pass.json"
test -f "$BASE/readiness_ppo/strict_pass.json"
export PYTHONPATH="$PWD/ai/src:$PWD/../verification_artifacts/b1b_unblock_20261206/numpy_abi:$PWD/../audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_STATIC_PEERS ROBOT_APLUS_OWNER_IDENTITY ROBOT_APLUS_TRACE_PATH ROBOT_APLUS_GZ_TRACE_PATH
declare -A domain=([moving_stop]=183 [sac]=184 [ppo]=185 [timeout]=186 [sensor_loss]=187)
mkdir "$BASE/motion"
for scenario in moving_stop sac ppo timeout sensor_loss; do
    export ROS_DOMAIN_ID="${domain[$scenario]}"
    export GZ_PARTITION=robot_aplus_qualification_command_bridge_${scenario}
    OUT=$BASE/motion/$scenario
    mkdir "$OUT"
    export BRIDGE_TRACE_DIR="$OUT" ROBOT_APLUS_TRACE_MODE=expanded
    validator=$PWD/ai/evidence/b1b_loopback_motion_qualification/validate_separated_traces.py
    args=(--preflight "$strict/run_10/approved_policy_fixture.json" --output "$OUT")
    case "$scenario" in
        moving_stop) args+=(--phase moving_stop) ;;
        sac|ppo) args+=(--phase bounded_navigation); algorithm=$scenario ;;
        timeout) args+=(--phase timeout); algorithm=sac ;;
        sensor_loss) args+=(--phase sensor_loss); algorithm=ppo ;;
    esac
    if [[ "$scenario" == timeout || "$scenario" == sensor_loss ]]; then
        validator=$PWD/ai/evidence/b1b_fault_closure/validate_recovery.py
    fi
    if [[ "$scenario" != moving_stop ]]; then
        if [[ "$algorithm" == sac ]]; then
            expected=9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54
        else
            expected=0c4f66119aa1ad32b08a89e192f206de455d395fc8a3a02cf201c4cb0ba420b5
        fi
        checkpoint=/mnt/c/Users/Viet.Nguyen.Van/projects/robot-aplus-week9-rl/results/$algorithm/extended_seed0/final_model.zip
        args+=(--algorithm "$algorithm" --checkpoint "$checkpoint" --expected-sha256 "$expected")
    fi
    cmd=(timeout -k 6s -s INT 85s /usr/bin/python3 ai/scripts/verify_policy_navigation.py "${args[@]}")
    printf '%q ' "${cmd[@]}" > "$OUT/command.txt"
    rc=0
    "${cmd[@]}" > "$OUT/probe.log" 2>&1 || rc=$?
    printf '%s\n' "$rc" > "$OUT/probe_exit.txt"
    test "$rc" -eq 0
    /usr/bin/python3 "$validator" "$OUT" > "$OUT/validator.log" 2>&1
    cp "$OUT/validator.log" "$OUT/strict_pass.json"
    cat "$OUT/strict_pass.json"
done
