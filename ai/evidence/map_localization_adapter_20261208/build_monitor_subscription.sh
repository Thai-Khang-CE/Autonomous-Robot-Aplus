#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/local_setup.bash
cd /home/nvviet05/robot_aplus_ws/repo
set +e
colcon --log-base ai/evidence/map_localization_adapter_20261208/monitor_subscription_colcon_log build --base-paths src --packages-select robot_aplus_description robot_aplus_simulation --build-base /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/build --install-base /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install --executor sequential > ai/evidence/map_localization_adapter_20261208/monitor_subscription_build.log 2>&1
rc=$?
printf '%s\n' "$rc" > ai/evidence/map_localization_adapter_20261208/monitor_subscription_build.exit_code.txt
cat ai/evidence/map_localization_adapter_20261208/monitor_subscription_build.log
exit "$rc"
