# Lệnh xác minh B26–B30

Chạy từ /home/nvviet05/robot_aplus_ws/repo trong Ubuntu 24.04 WSL. Interpreter:
  /home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/bin/python

Khởi tạo trước mỗi probe:
  source /opt/ros/jazzy/setup.bash
  source /home/nvviet05/robot_aplus_ws/safety_gate_evidence/install/setup.bash
  unset GALLIUM_DRIVER ROS_STATIC_PEERS ROS_LOCALHOST_ONLY
  export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  export PYTHONPATH="$PWD/ai/src:$PYTHONPATH"
  export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1

Build:
  colcon --log-base /home/nvviet05/robot_aplus_ws/safety_gate_evidence/build-log-bridge build --base-paths /home/nvviet05/robot_aplus_ws/repo/src --packages-select robot_aplus_description robot_aplus_simulation --build-base /home/nvviet05/robot_aplus_ws/safety_gate_evidence/build --install-base /home/nvviet05/robot_aplus_ws/safety_gate_evidence/install

Mỗi probe sau có dạng:
  ROS_DOMAIN_ID=ID GZ_PARTITION=robot_aplus_qualification_gate_PARTITION timeout -k 12s 65s PYTHON ai/scripts/qualify_gazebo_stop.py --phase PHASE --output /home/nvviet05/robot_aplus_ws/safety_gate_evidence/OUTPUT --preflight /home/nvviet05/robot_aplus_ws/safety_gate_evidence/preflight_status/approved_fixture.json

Thay ID / PARTITION / PHASE / OUTPUT lần lượt:
  187 / pause_status / pause_resume / pause_resume_status
  188 / yaw_timeout_status / angular_candidate_timeout / angular_candidate_timeout_status
  189 / yaw_supervisor_status / angular_supervisor_loss / angular_supervisor_loss_status
  190 / yaw_bridge_status / angular_bridge_loss / angular_bridge_loss_status
  191 / yaw_estop_status / angular_emergency_stop / angular_emergency_stop_status
  192 / pause_final / pause_resume / pause_resume_final

Preflight ID 186, partition preflight_status, phase preflight, output preflight_status, không có --preflight. PYTHON là interpreter tuyệt đối nêu trên. Mỗi lệnh stdout vào file cùng tên .log ở evidence; tất cả sáu lượt cuối exit 0.

Regression:
  PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 timeout 150s PYTHON -m pytest -o addopts= -p no:cacheprovider -q
  123 passed in 45.05s, exit 0.
