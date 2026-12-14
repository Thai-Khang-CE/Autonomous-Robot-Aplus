set -e
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source ../verification_artifacts/b1b_unblock_20261206/install/local_setup.bash
BASE=$PWD/ai/evidence/b1b_command_bridge_isolation
export PYTHONPATH="$PWD/ai/src:$PWD/../audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
rc=0
timeout 25s /usr/bin/python3 -c 'import numpy; print(numpy.__version__,flush=True); from gz.transport13 import Node; print(Node,flush=True); import stable_baselines3; print(stable_baselines3.__version__)' > "$BASE/worker_numpy2_import_order.log" 2>&1 || rc=$?
printf '%s\n' "$rc" > "$BASE/worker_numpy2_import_order.exit"
tail -20 "$BASE/worker_numpy2_import_order.log"
exit "$rc"
