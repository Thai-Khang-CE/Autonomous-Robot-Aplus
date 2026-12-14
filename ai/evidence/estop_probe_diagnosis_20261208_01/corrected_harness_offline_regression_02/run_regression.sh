#!/usr/bin/env bash
set -eo pipefail
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/setup.bash
export PYTHONPATH=/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:/home/nvviet05/robot_aplus_ws/repo/ai/src:/home/nvviet05/robot_aplus_ws/repo/ai/scripts:/opt/ros/jazzy/lib/python3.12/site-packages:/opt/ros/jazzy/opt/gz_sim_vendor/lib/python:/opt/ros/jazzy/opt/sdformat_vendor/lib/python:/opt/ros/jazzy/opt/gz_transport_vendor/lib/python:/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python
RUN=/home/nvviet05/robot_aplus_ws/repo/ai/evidence/estop_probe_diagnosis_20261208_01/corrected_harness_offline_regression_02
printf '%s\n' "repo=/home/nvviet05/robot_aplus_ws/repo" "python=/usr/bin/python3" "python_version=$(/usr/bin/python3 --version)" "ros_distro=$ROS_DISTRO" "gazebo=Harmonic 8.15.0 (previously verified; no Gazebo process launched)" "branch=$(git branch --show-current)" "head=$(git rev-parse HEAD)" > "$RUN/environment.txt"
printf '%s\n' "PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest ai/tests -o addopts= -q -rA --junitxml=$RUN/pytest.xml" "colcon --log-base $RUN/colcon_log build --packages-select robot_aplus_description robot_aplus_simulation --build-base /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/build --install-base /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install" "/usr/bin/python3 -m py_compile ai/scripts/verify_stage_c_navigation_prearm.py ai/src/robot_aplus_rl/bounded_motion.py ai/tests/test_bounded_motion.py /home/nvviet05/robot_aplus_ws/repo/ai/evidence/estop_probe_diagnosis_20261208_01/native_arm_ppo_bounded_08s_01/offline_stop_reanalysis.py" "git diff --check" > "$RUN/commands.txt"
set +e
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest ai/tests -o addopts= -q -rA --junitxml="$RUN/pytest.xml" > "$RUN/pytest.log" 2>&1
pytest_status=$?
printf '%s\n' "$pytest_status" > "$RUN/pytest_exit_code.txt"
colcon --log-base "$RUN/colcon_log" build --packages-select robot_aplus_description robot_aplus_simulation --build-base /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/build --install-base /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install > "$RUN/colcon.log" 2>&1
colcon_status=$?
printf '%s\n' "$colcon_status" > "$RUN/colcon_exit_code.txt"
/usr/bin/python3 -m py_compile ai/scripts/verify_stage_c_navigation_prearm.py ai/src/robot_aplus_rl/bounded_motion.py ai/tests/test_bounded_motion.py "$RUN/../native_arm_ppo_bounded_08s_01/offline_stop_reanalysis.py" > "$RUN/py_compile.log" 2>&1
pycompile_status=$?
printf '%s\n' "$pycompile_status" > "$RUN/py_compile_exit_code.txt"
git diff --check > "$RUN/diff_check.log" 2>&1
diff_status=$?
printf '%s\n' "$diff_status" > "$RUN/diff_check_exit_code.txt"
python3 - "$RUN" <<'PY'
from pathlib import Path
import sys
root = Path("/home/nvviet05/robot_aplus_ws/repo")
run = Path(sys.argv[1])
paths = [
    root / "ai/src/robot_aplus_rl/bounded_motion.py",
    root / "ai/tests/test_bounded_motion.py",
    root / "ai/scripts/verify_stage_c_navigation_prearm.py",
    root / "ai/docs/b1b_ppo_bounded_stop_harness_correction_2026-12-08.md",
    root / "ai/evidence/estop_probe_diagnosis_20261208_01/native_arm_ppo_bounded_08s_01/offline_stop_reanalysis.py",
]
bad=[]
for path in paths:
    for number,line in enumerate(path.read_text(encoding="utf-8").splitlines(),1):
        if line.endswith((" ","\t")):
            bad.append(f"{path.relative_to(root)}:{number}")
(run / "untracked_whitespace_check.txt").write_text(
    "PASS\n" if not bad else "FAIL\n" + "\n".join(bad) + "\n",
    encoding="utf-8",
)
sys.exit(bool(bad))
PY
whitespace_status=$?
printf '%s\n' "$whitespace_status" > "$RUN/untracked_whitespace_exit_code.txt"
git status --short --branch > "$RUN/git_status.txt"
git diff --stat > "$RUN/git_diff_stat.txt"
git diff -- ai/scripts/verify_stage_c_navigation_prearm.py > "$RUN/harness_diff.patch"
printf 'pytest_exit=%s colcon_exit=%s py_compile_exit=%s diff_check_exit=%s untracked_whitespace_exit=%s\n' "$pytest_status" "$colcon_status" "$pycompile_status" "$diff_status" "$whitespace_status"
