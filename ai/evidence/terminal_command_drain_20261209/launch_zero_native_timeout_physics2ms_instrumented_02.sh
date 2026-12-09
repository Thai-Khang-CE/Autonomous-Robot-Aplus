#!/bin/bash
set -u
set -o noclobber
cd /home/nvviet05/robot_aplus_ws/repo
bash ai/evidence/terminal_command_drain_20261209/run_zero_native_timeout_physics2ms_instrumented_02.sh > ai/evidence/terminal_command_drain_20261209/zero_native_timeout_physics2ms_02.launcher.log 2>&1
result=$?
echo "$result" > ai/evidence/terminal_command_drain_20261209/zero_native_timeout_physics2ms_02.exit
exit "$result"
