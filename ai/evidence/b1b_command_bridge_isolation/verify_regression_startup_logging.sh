#!/usr/bin/env bash
set -eo pipefail
umask 077
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
WORKSPACE=$PWD/../verification_artifacts/b1b_unblock_20261206
source "$WORKSPACE/install/local_setup.bash"
source ../bridge_diagnostic/install/local_setup.bash
OUT=$PWD/ai/evidence/b1b_command_bridge_isolation/regression_startup_logging
mkdir "$OUT"
export PYTHONPATH="$PWD/ai/src:$PWD/ai/scripts:$WORKSPACE/numpy_abi:$PWD/../audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
exec 9>"$OUT/commands.log"
export BASH_XTRACEFD=9
set -x
(
    /usr/bin/python3 --version
    gz sim --version
    dpkg-query -W ros-jazzy-rmw-fastrtps-cpp ros-jazzy-ros-gz-bridge
    /usr/bin/python3 -c 'import numpy, gymnasium, stable_baselines3; from gz.transport13 import Node; print(numpy.__version__, gymnasium.__version__, stable_baselines3.__version__, Node)'
) > "$OUT/versions.log" 2>&1
pytest_code=0
# Historical numerical tests import pandas from the original venv.
PYTHONPATH="${PYTHONPATH/:$WORKSPACE\/numpy_abi/}" timeout 120s /usr/bin/python3 -m pytest > "$OUT/pytest.log" 2>&1 || pytest_code=$?
build_code=0
timeout -k 5s 90s colcon --log-base "$OUT/colcon_logs" build --packages-select robot_aplus_description robot_aplus_simulation --build-base "$WORKSPACE/build" --install-base "$WORKSPACE/install" --event-handlers console_direct+ > "$OUT/colcon.log" 2>&1 || build_code=$?
compile_code=0
/usr/bin/python3 -m py_compile ai/scripts/verify_policy_navigation.py ai/src/robot_aplus_rl/ros_policy_worker.py ai/src/robot_aplus_rl/ros_command_supervisor.py src/robot_aplus_simulation/launch/simulation.launch.py ai/evidence/b1b_command_bridge_isolation/{analyze_original_ust,qualify_startup_logging,validate_correlated_motion,validate_disarmed}.py > "$OUT/py_compile.log" 2>&1 || compile_code=$?
xacro_code=0
(
    for mode in true false; do
        ros2 run xacro xacro src/robot_aplus_simulation/urdf/simulation.urdf.xacro "motion_qualification:=$mode" > "$OUT/$mode.urdf"
    done
    /usr/bin/python3 - "$OUT" <<'PY'
import sys
from pathlib import Path
from xml.etree import ElementTree

output = Path(sys.argv[1])
sensor_path = "./gazebo[@reference='lidar_link']/sensor"
for mode, expected in (("true", "20"), ("false", "10")):
    sensor = ElementTree.parse(output / f"{mode}.urdf").find(sensor_path)
    assert sensor.findtext("update_rate") == expected
    assert sensor.findtext("lidar/scan/horizontal/samples") == "360"
    print(mode, expected, "Hz; 360 rays")
PY
) > "$OUT/xacro.log" 2>&1 || xacro_code=$?
diff_code=0
git diff --check > "$OUT/git_diff_check.log" 2>&1 || diff_code=$?
printf 'pytest=%s\ncolcon=%s\npy_compile=%s\nxacro=%s\ngit_diff_check=%s\n' "$pytest_code" "$build_code" "$compile_code" "$xacro_code" "$diff_code" > "$OUT/exit_codes.txt"
git rev-parse HEAD > "$OUT/git_head.txt"
git status --short --branch > "$OUT/git_status.txt"
git diff --stat > "$OUT/git_diff_stat.txt"
cat "$OUT/exit_codes.txt"
test "$pytest_code" -eq 0 && test "$build_code" -eq 0 && test "$compile_code" -eq 0 && test "$xacro_code" -eq 0 && test "$diff_code" -eq 0
