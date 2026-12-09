# Stage B0 report — Pre-live Safety Verification

Ubuntu 24.04.5 WSL2, ROS 2 Jazzy, Python 3.12.3, SB3 2.9.2 and Torch CPU 2.15.0. Local main remains at `063012aa6fc618045ee6b0875ef1aaf56db14306`. Work is on `feat/gazebo-policy-adapter`.

| Task | Result | Evidence |
|---|---|---|
| B01 | PASS | Reviewed Stage A diff and logs. Staged exactly 13 text files, checked `git diff --cached --check`, binary numstat and credential patterns in diff. Re-ran 90 pytest PASS, exit 0. Local commit `f9beac8b28d8c1f8d82b63ad46ae1a53dc0ecc81`. |
| B02 | PASS | Compared five synthetic scenarios and one recorded Gazebo scan. Xacro expansion confirmed origin, direction and height. [Sensor comparison](sensor_equivalence_report.md) |
| B03 | PASS offline | Separate-process supervisor with a steady-clock loop. A worker blocked in inference still resulted in stale candidate cutoff. |
| B04 | PASS configuration and mock | Worker only publishes TwistStamped candidates on `/cmd_vel_policy`. Supervisor owns Twist output `/cmd_vel` in this configuration. Competing publishers checked by graph guard. |
| B05 | PASS offline | Injected stale data, invalid scan/frame, missing TF, non-finite commands, blocked policy and emergency stop. [Safety evidence](command_safety_verification.md) |
| B06 | PASS | 117 pytest in 9,44 s, comprising 90 previous and 27 new cases. Gymnasium and SB3 checkers PASS, exit 0. Supervisor imports with ROS Jazzy without loading Torch/SB3. |

## Executed commands

B01 used the Poetry venv interpreter verified in Stage A with current source through PYTHONPATH. B06 ran from repository root. Pytest plugin autoload was disabled to prevent ROS launch-testing plugins loading system dependencies outside the offline suite.

```bash
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/ai/src:${PYTHONPATH:-}"
export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
py="$HOME/robot_aplus_ws/audit_sandbox/ai_source/.venv/bin/python"
out="$HOME/robot_aplus_ws/stage_b0_evidence"
timeout 150s "$py" -m pytest -o addopts= -p no:cacheprovider -q -s
timeout 90s "$py" ai/scripts/check_environment.py --output "$out/environment.json"
```

Raw logs outside Git: `~/robot_aplus_ws/stage_b0_evidence/`. `stage-a-review.log` contains 90 B01 results. `sensor-comparison.json` contains each sensor vector and metric. `description.urdf` is the expanded Xacro. `prelive-tests.log` records versions, timing, 117 pytest, candidate age at zero and checkers.

**NOT RUN** · ROS DDS end-to-end, blocking external publishers, Gazebo zero receipt and braking, deterministic reset, closed-loop simulation motion and hardware. B0 results support review but do not prove fail-safe stopping if supervisor, bridge or controller disconnects. Stage B1 awaits separate approval.
