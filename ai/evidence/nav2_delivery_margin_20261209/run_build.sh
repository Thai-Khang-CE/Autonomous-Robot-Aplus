#!/bin/bash
set -eo pipefail
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/bridge_diagnostic/install/local_setup.bash
set +e
timeout 300s colcon --log-base ai/evidence/nav2_delivery_margin_20261209/colcon_logs build --base-paths src --packages-select robot_aplus_description robot_aplus_simulation --build-base /home/nvviet05/robot_aplus_ws/verification_artifacts/nav2_delivery_margin_20261209/build --install-base /home/nvviet05/robot_aplus_ws/verification_artifacts/nav2_delivery_margin_20261209/install --event-handlers console_direct+ > ai/evidence/nav2_delivery_margin_20261209/colcon_build.log 2>&1
build_status=$?
echo "$build_status" > ai/evidence/nav2_delivery_margin_20261209/colcon_build.exit
exit "$build_status"
