#!/usr/bin/env bash
set -e -o pipefail
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
WORKSPACE=$PWD/../verification_artifacts/b1b_unblock_20261206
source "$WORKSPACE/install/local_setup.bash"
OUT=$PWD/ai/evidence/b1b_fault_closure/regression_final
mkdir "$OUT"
ROBOT_APLUS_AI_VENV=$PWD/../audit_sandbox/ai_source/.venv
export PYTHONPATH="$PWD/ai/src:$PWD/ai/scripts:$PYTHONPATH"
set +e
export ROBOT_APLUS_AI_VENV
timeout 120s /usr/bin/python3 -c '
import os, sys
sys.path.insert(0, os.path.join(os.environ["ROBOT_APLUS_AI_VENV"], "lib/python3.12/site-packages"))
import pytest
raise SystemExit(pytest.main())
'  > "$OUT/pytest.log" 2>&1
pytest_code=$?
timeout -k 5s 90s colcon --log-base "$OUT/colcon_logs" build --packages-select robot_aplus_description robot_aplus_simulation --build-base "$WORKSPACE/build" --install-base "$WORKSPACE/install" --event-handlers console_direct+ > "$OUT/colcon.log" 2>&1
build_code=$?
python3 -m py_compile ai/scripts/verify_policy_navigation.py ai/src/robot_aplus_rl/ros_policy_worker.py ai/evidence/b1b_fault_closure/validate_recovery.py ai/evidence/b1b_fault_closure/capture_bridge_wait.py > "$OUT/py_compile.log" 2>&1
compile_code=$?
git diff --check > "$OUT/git_diff_check.log" 2>&1
diff_code=$?
printf 'pytest=%s\ncolcon=%s\npy_compile=%s\ngit_diff_check=%s\n' "$pytest_code" "$build_code" "$compile_code" "$diff_code" > "$OUT/exit_codes.txt"
test "$pytest_code" -eq 0 && test "$build_code" -eq 0 && test "$compile_code" -eq 0 && test "$diff_code" -eq 0
