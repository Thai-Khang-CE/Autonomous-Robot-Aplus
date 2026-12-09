#!/usr/bin/env bash
set -eo pipefail
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source ../verification_artifacts/shutdown_diag_20261206/install/local_setup.bash
source ../bridge_diagnostic/install/local_setup.bash
export PYTHONPATH="$PWD/ai/src:$PWD/../audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=218 GZ_PARTITION=robot_aplus_qualification_topology_probe_01
unset ROS_STATIC_PEERS
OUT=$PWD/ai/evidence/sac_readiness_diagnostic/topology_monitor_probe
/usr/bin/python3 -u -m robot_aplus_rl.gz_clock_topology_monitor > "$OUT/monitor.log" 2> "$OUT/monitor.err" & monitor=$!
sleep 2
set +e
timeout -k 6s 90s /usr/bin/python3 ai/scripts/verify_policy_navigation.py --phase preflight --output "$OUT/preflight" > "$OUT/preflight.log" 2>&1
rc=$?
echo "$rc" > "$OUT/exit"
kill "$monitor" 2>/dev/null
wait "$monitor" 2>/dev/null
exit "$rc"
