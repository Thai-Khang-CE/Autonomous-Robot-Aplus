# B87 verification environment recovery

- Repository: `/home/nvviet05/robot_aplus_ws/repo`; branch `feat/gazebo-policy-adapter`; HEAD `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`.
- Original venv `/home/nvviet05/robot_aplus_env/ai-venv` remains but lacks pytest. Reused venv: `/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv` (Python 3.12.3; pytest, gymnasium, numpy, torch available). No environment created/deleted/installed.
- ROS 2 Jazzy `/opt/ros/jazzy`, Gazebo Harmonic `gz sim 8.15.0`, RMW `rmw_fastrtps_cpp`; `colcon` available.
- Final test: source ROS Jazzy; add `ai/src`, audit venv site-packages and Jazzy Python modules to PYTHONPATH; `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest ai/tests -ra` → **149 passed**, 1 matplotlib warning. Log: `ai/evidence/subscription_recovery/pytest_b87_final.log`.
- Final build: `source /opt/ros/jazzy/setup.bash && source install/setup.bash && colcon --log-base /tmp/b87b_colcon_verified build --base-paths src --packages-select robot_aplus_description robot_aplus_simulation` → **2 packages finished**, exit 0. Log: `ai/evidence/subscription_recovery/colcon_b87_final.log`.
- ROS trace extension: `ros2 trace --help` has no `trace` command in the current ROS CLI. Nothing additionally installed.
- CMake blocked in `p9_client_rpc` during the previous build; after WSL shell recovery, the bounded build completed in <1s. No hanging colcon/cmake process remained observable.
- Safety limits unchanged: watchdog 300 ms, emergency-stop 0.85 s. B87 runs were zero-only.
