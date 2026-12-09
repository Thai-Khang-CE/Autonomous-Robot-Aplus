set -e
source /opt/ros/jazzy/setup.bash
source ~/robot_aplus_ws/bridge_diagnostic/install/local_setup.bash
source ~/robot_aplus_ws/verification_artifacts/shutdown_diag_20261206/install/local_setup.bash
export PYTHONPATH="$PWD/ai/src:$PYTHONPATH:$HOME/robot_aplus_env/ai-venv/lib/python3.12/site-packages"
export ROS_DOMAIN_ID=209 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS='' RMW_IMPLEMENTATION=rmw_fastrtps_cpp GZ_PARTITION=robot_aplus_qualification_native_shutdown_replay_01 BRIDGE_TRACE_DIR="$1"
set +e
timeout --preserve-status --signal=INT --kill-after=6s 120s /usr/bin/python3 ai/scripts/verify_policy_navigation.py --phase preflight --verify-zero-arm --zero-arm-observation-seconds 1.0 --output "$1"
rc=$?
printf "%s\n" "$rc" > "$1/probe.exit"
exit "$rc"
