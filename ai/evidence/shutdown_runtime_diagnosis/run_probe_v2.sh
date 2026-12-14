set -eo pipefail
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source install/setup.bash
source ../bridge_diagnostic/install/local_setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=152 GZ_PARTITION=robot_aplus_shutdown_runtime_diagnosis_02
unset ROS_STATIC_PEERS ROBOT_APLUS_TRACE_PATH ROBOT_APLUS_OWNER_IDENTITY AP_OWNER_MARKER
export PYTHONPATH="$PWD/ai/src:$PWD/../audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
E=$PWD/ai/evidence/shutdown_runtime_diagnosis
set +e
timeout -k 5s 70s python3 "$E/probe_v2.py" > "$E/probe_v2.log" 2>&1
rc=$?
printf 'shutdown probe %s\n' "$rc" > "$E/probe_v2.exit"
exit "$rc"
