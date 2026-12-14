from pathlib import Path
import json
import sys

import numpy as np
from robot_aplus_rl.policy_runtime import PolicyRuntime

if sys.argv[1] == "numpy1":
    from numpy.core import numeric
    assert np.__version__ == "1.26.4"
    sys.modules.setdefault("numpy._core.numeric", numeric)

root = Path("/mnt/c/Users/Viet.Nguyen.Van/projects/robot-aplus-week9-rl/results")
checkpoints = {
    "sac": "9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54",
    "ppo": "0c4f66119aa1ad32b08a89e192f206de455d395fc8a3a02cf201c4cb0ba420b5",
}
outputs = {}
for algorithm, digest in checkpoints.items():
    runtime = PolicyRuntime.load(root / algorithm / "extended_seed0/final_model.zip",
                                 algorithm, expected_sha256=digest)
    box = runtime._model.observation_space
    samples = np.random.default_rng(52).uniform(box.low, box.high, (64, 11)).astype(np.float32)
    outputs[algorithm] = [runtime.predict(row).tolist() for row in samples]
print(json.dumps({"numpy": np.__version__, "actions": outputs}))
