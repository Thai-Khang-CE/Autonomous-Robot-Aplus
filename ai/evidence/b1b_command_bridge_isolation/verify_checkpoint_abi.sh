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
test ! -e "$NUMPY_COMPAT/sitecustomize.py"
for mode in numpy1 numpy2; do
    if [[ "$mode" == numpy1 ]]; then
        test_python_path=$PYTHONPATH
    else
        test_python_path="${PYTHONPATH/:$NUMPY_COMPAT\//}"
        test_python_path="${test_python_path/:$NUMPY_COMPAT/}"
    fi
    PYTHONPATH="$test_python_path" timeout 30s /usr/bin/python3 "$OUT/compare_checkpoint_abi.py" "$mode" > "$OUT/checkpoint_$mode.json" 2> "$OUT/checkpoint_$mode.stderr"
done
/usr/bin/python3 - "$OUT" <<'PYCODE'
import json
from pathlib import Path
import sys
import numpy as np

p = Path(sys.argv[1])
old, new = (json.loads((p/f"checkpoint_{mode}.json").read_text()) for mode in ("numpy1", "numpy2"))
assert old["numpy"] == "1.26.4" and new["numpy"].startswith("2.")
for algorithm in ("sac", "ppo"):
    a, b = np.array(old["actions"][algorithm]), np.array(new["actions"][algorithm])
    assert a.shape == b.shape == (64, 2)
    assert np.allclose(a, b, atol=1e-6, rtol=0)
    print(algorithm, len(a), np.max(np.abs(a - b)))
PYCODE
cp -n "$OUT/checkpoint_numpy_sitecustomize.py" "$NUMPY_COMPAT/sitecustomize.py"
