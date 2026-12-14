set -eo pipefail
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source ../verification_artifacts/b1b_unblock_20261206/install/local_setup.bash
source ../bridge_diagnostic/install/local_setup.bash
OUT=$PWD/ai/evidence/b1b_command_bridge_isolation
NUMPY_COMPAT=$PWD/../verification_artifacts/b1b_unblock_20261206/numpy_abi
mkdir -p "$NUMPY_COMPAT"
test -e "$NUMPY_COMPAT/numpy" || ln -s /usr/lib/python3/dist-packages/numpy "$NUMPY_COMPAT/numpy"
export PYTHONPATH="$PWD/ai/src:$NUMPY_COMPAT:$PWD/../audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
rc=0
timeout 25s /usr/bin/python3 -c 'import numpy, stable_baselines3, gymnasium, rclpy; from gz.transport13 import Node; print(numpy.__version__, numpy.__file__, stable_baselines3.__version__, gymnasium.__version__, Node)' > "$OUT/worker_import_numpy_abi.log" 2>&1 || rc=$?
printf '%s\n' "$rc" > "$OUT/worker_import_numpy_abi.exit"
cat "$OUT/worker_import_numpy_abi.log"
exit "$rc"
