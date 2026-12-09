#!/bin/bash
set -o noclobber
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/bridge_diagnostic/install/local_setup.bash
timeout -s INT -k 15s 180s colcon --log-base ai/evidence/functional_naming_migration_20261209/colcon_logs_02 build --base-paths src --packages-select robot_aplus_description robot_aplus_simulation --executor sequential --build-base /home/nvviet05/robot_aplus_ws/verification_artifacts/functional_naming_verification_20261209/build --install-base /home/nvviet05/robot_aplus_ws/verification_artifacts/functional_naming_verification_20261209/install --cmake-args -DBUILD_TESTING=OFF > ai/evidence/functional_naming_migration_20261209/colcon_build_02.log 2>&1
code=$?
echo "$code" > ai/evidence/functional_naming_migration_20261209/colcon_build_02.exit
exit "$code"
