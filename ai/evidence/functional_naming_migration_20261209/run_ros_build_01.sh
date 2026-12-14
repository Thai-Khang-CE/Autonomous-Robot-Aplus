#!/bin/bash
set -o noclobber
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/bridge_diagnostic/install/local_setup.bash
timeout -s INT -k 15s 180s colcon --log-base ai/evidence/functional_naming_migration_20261209/colcon_logs build --base-paths src --packages-select robot_aplus_description robot_aplus_simulation --executor sequential --build-base /home/nvviet05/robot_aplus_ws/verification_artifacts/nav2_dependency_guard_20261209/build --install-base /home/nvviet05/robot_aplus_ws/verification_artifacts/nav2_dependency_guard_20261209/install --cmake-args -DBUILD_TESTING=OFF > ai/evidence/functional_naming_migration_20261209/colcon_build.log 2>&1
code=$?
echo "$code" > ai/evidence/functional_naming_migration_20261209/colcon_build.exit
exit "$code"
