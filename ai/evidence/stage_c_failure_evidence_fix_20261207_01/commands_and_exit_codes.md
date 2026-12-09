# Verification commands and outcomes

Environment: Ubuntu 24.04.5 WSL2, ROS 2 Jazzy, Gazebo Harmonic 8.15.0, Python 3.12.3, pytest 9.2.0.

| Check | Command / configuration | Exit | Result |
|---|---|---:|---|
| Focused new tests | PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q -o addopts= ai/tests/test_stage_c_evidence.py with PYTHONPATH=$PWD/ai/src:$PWD/ai/scripts:$PYTHONPATH | 0 | 3 passed |
| Full pytest | PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q -o addopts= ai/tests with same source paths | 0 | 329 passed |
| Compile | python -m compileall -q ai/scripts ai/src/robot_aplus_rl ai/tests src/robot_aplus_simulation/launch | 0 | PASS |
| ROS build | colcon --log-base <fresh-log-dir> build --base-paths /home/nvviet05/robot_aplus_ws/repo/src --packages-up-to robot_aplus_simulation --build-base <fresh-build-dir> --install-base <fresh-install-dir> --event-handlers console_direct+ using ROS system Python | 0 | 2 packages finished |
| Diff whitespace | git diff --check | 0 | PASS |

Preserved failed setup attempts:
- Focused pytest before placing the helper alongside the runner: exit 2, installed package resolved to the separate audit-sandbox source and did not contain the new helper. Corrected by using a script-local helper import; the later focused test passed.
- A shell attempt with set -u failed while sourcing ROS setup (AMENT_TRACE_SETUP_FILES unset); no test began.
- First colcon syntax placed --log-base after build: exit 2, no package configured.
- Corrected colcon syntax while venv Python was active: exit 1 because that environment lacks catkin_pkg; no source failure indicated.
- Final fresh build used ROS system Python and passed.

The failed bounded moving-stop Gazebo attempt is preserved separately at ../stage_c_renderer_default_motion_stop_20261207_01/run_output/. No Gazebo motion was run after it.

## Exact invocations used

All Python commands ran after sourcing /opt/ros/jazzy/setup.bash, the existing unique_v3 install setup, and the existing audit-sandbox venv; PYTHONPATH began with the repository ai/src and ai/scripts directories. Pytest plugin autoload was disabled as recorded above.

Focused tests:
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q -o addopts= ai/tests/test_stage_c_evidence.py
Exit 0.

Full tests:
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q -o addopts= ai/tests
Exit 0.

Compile:
python -m compileall -q ai/scripts ai/src/robot_aplus_rl ai/tests src/robot_aplus_simulation/launch
Exit 0.

Final ROS build ran without activating the venv:
colcon --log-base /home/nvviet05/robot_aplus_ws/verification_artifacts/stage_c_failure_evidence_fix_20261207_01_systempython/log build --base-paths /home/nvviet05/robot_aplus_ws/repo/src --packages-up-to robot_aplus_simulation --build-base /home/nvviet05/robot_aplus_ws/verification_artifacts/stage_c_failure_evidence_fix_20261207_01_systempython/build --install-base /home/nvviet05/robot_aplus_ws/verification_artifacts/stage_c_failure_evidence_fix_20261207_01_systempython/install --event-handlers console_direct+
Exit 0.

Whitespace check:
git diff --check
Exit 0.

The first focused pytest attempt used the installed package from audit_sandbox without the new local helper module and failed collection with ModuleNotFoundError (exit 2). The helper was moved beside the runner, whose script directory is on sys.path for direct execution; tests load that helper by its file path. This environment/import discovery is retained here and did not alter ROS behavior.
