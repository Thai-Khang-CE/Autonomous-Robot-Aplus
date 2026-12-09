# Phục hồi môi trường kiểm chứng B87

- Repo: `/home/nvviet05/robot_aplus_ws/repo`; branch `feat/gazebo-policy-adapter`; HEAD `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`.
- Venv ban đầu `/home/nvviet05/robot_aplus_env/ai-venv` còn tồn tại nhưng thiếu pytest. Venv tái sử dụng được: `/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv` (Python 3.12.3; pytest, gymnasium, numpy, torch có sẵn). Không tạo/xóa/cài environment.
- ROS 2 Jazzy `/opt/ros/jazzy`, Gazebo Harmonic `gz sim 8.15.0`, RMW `rmw_fastrtps_cpp`; `colcon` khả dụng.
- Test cuối: source ROS Jazzy; PYTHONPATH thêm `ai/src`, venv audit site-packages và Jazzy Python modules; `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest ai/tests -ra` → **149 passed**, 1 matplotlib warning. Log: `ai/evidence/subscription_recovery/pytest_b87_final.log`.
- Build cuối: `source /opt/ros/jazzy/setup.bash && source install/setup.bash && colcon --log-base /tmp/b87b_colcon_verified build --base-paths src --packages-select robot_aplus_description robot_aplus_simulation` → **2 packages finished**, exit 0. Log: `ai/evidence/subscription_recovery/colcon_b87_final.log`.
- ROS trace extension: `ros2 trace --help` không có lệnh `trace` trong ROS CLI hiện tại. Không cài thêm.
- CMake bị block `p9_client_rpc` trong lần build trước; sau khi WSL shell phục hồi, bounded build hoàn tất <1s. Không còn colcon/cmake process treo quan sát được.
- Giới hạn an toàn giữ nguyên: watchdog 300 ms, emergency-stop 0.85 s. Các chạy B87 chỉ zero-only.
