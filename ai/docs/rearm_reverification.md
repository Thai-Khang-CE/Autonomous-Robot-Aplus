# Kết quả kiểm chứng re-arm chỉ với lệnh zero

## Kết quả

| Hạng mục | Trạng thái | Bằng chứng |
|---|---|---|
| Bảo toàn bằng chứng và kiểm tra shutdown | PASS | Windows/WSL timeline, bản sao diff/tar chưa commit, SHA-256 |
| Một clock source/PID Gazebo cho mỗi fixture | PASS | fresh_reset_all_timed, fresh_reset_time và rearm_* topology/PID start-ticks; clock publisher max=1 |
| Mất watchdog trước hay sau interruption | PASS | publisher mất sau Windows restart/WSL boot; plugin destroy trong cùng PID ngay sau reset |
| Reset all và time_only làm mất dynamic model/plugin | PASS | plugin lifecycle logs; model_lifecycle_time trước có robot_aplus, sau không |
| Reset mở epoch, xóa dữ liệu cũ, từ chối arm ngay | PASS | rearm_all/rearm_time: initial_arm=true, post_reset_arm=false; supervisor log sim=None/has_inputs=False |
| Respawn có kiểm soát, watchdog mới, fresh data, arm mới | PASS trong hai fixture | rearm_all: 97 zero final commands; rearm_time: 107 zero final commands; new_epoch_rearm=true |
| Candidate timestamp epoch cũ | PASS cho reset all | rearm_all_stale: stale_command trong supervisor log, 133/133 final commands zero |
| Không lệnh nonzero | PASS trên các fixture có supervisor | final_commands.csv: rearm_all 97, rearm_time 107, rearm_all_stale 133; các lần FAIL khởi động cũng chỉ zero |
| Lặp lại dưới tải máy | FAIL an toàn ở ba lần time_only bổ sung | watchdog simulator_stalled trước reset, supervisor từ chối initial arm; raw FAIL giữ nguyên, không nới watchdog 300 ms |
| Hồi quy pytest | PASS | 146/146 bài kiểm thử |
| ROS build | PASS | robot_aplus_description, robot_aplus_simulation |
| PPO/SAC motion, training, benchmark | NOT RUN | Ngoài phạm vi |

Ở ba lần thử time_only bổ sung, Gazebo PreUpdate không đáp ứng trong giới hạn watchdog 300 ms và chốt simulator_stalled trước reset. Đây là từ chối an toàn, không phải bằng chứng re-arm sai. Một lần time_only trước đó đã PASS đầy đủ; ba lần sau bị simulator_stalled ngay trước arm, kể cả khi đã bỏ truy vấn model đồng bộ và giảm tần suất đo topology. Nguyên nhân khoảng ngừng PreUpdate chưa được định lượng riêng; repeatability dưới tải vẫn là rủi ro. Không gọi bài motion để đo lại giới hạn dừng 0,85 s.

Các lệnh đã dùng: python3 ai/scripts/trace_clock_prearm.py --reset hoặc --reset-time-only --output PATH; python3 ai/scripts/verify_clock_rearm.py --reset-mode all hoặc time_only --output PATH; PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=ai/src:$PYTHONPATH /home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/bin/python -m pytest -q ai/tests; colcon --log-base PATH build --base-paths src --packages-select robot_aplus_description robot_aplus_simulation --build-base PATH --install-base PATH. Mỗi fixture source ROS Jazzy và install đã build, đặt ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST, ROS_DOMAIN_ID riêng và GZ_PARTITION=robot_aplus_qualification_*.

Raw clock CSV, topology/PID, model list, plugin và supervisor logs, commands CSV, stdout PASS/FAIL, Windows events và SHA256SUMS ở ../evidence/watchdog_lifecycle/. Không push, merge, đổi main, checkpoint hay Overleaf. Không mở cổng SAC motion trong lượt này; quy trình respawn đã chứng minh với zero commands, còn cần đánh giá lại dưới tải trước bất kỳ thử nghiệm chuyển động nào.

## Git tại thời điểm dừng

Nhánh feat/gazebo-policy-adapter; HEAD ac19312596b63a0e2b01876a0278751267a72133. Không commit mới. Trạng thái git status --porcelain=v1:

    M .gitattributes
    M ai/scripts/trace_clock_prearm.py
    M ai/src/robot_aplus_rl/ros_command_supervisor.py
    M ai/tests/test_ros_command_routes.py
    M src/robot_aplus_simulation/launch/simulation.launch.py
    M src/robot_aplus_simulation/src/command_watchdog.cpp
    ?? ai/docs/clock_epoch_integration.md
    ?? ai/docs/clock_rearm_acceptance.md
    ?? ai/docs/interrupted_session_recovery.md
    ?? ai/docs/rearm_reverification.md
    ?? ai/docs/supervisor_rearm_verification.md
    ?? ai/docs/watchdog_lifecycle_analysis.md
    ?? ai/evidence/clock_epoch_integration/
    ?? ai/evidence/watchdog_lifecycle/
    ?? ai/scripts/verify_clock_rearm.py

Các tệp B57–B62 chưa commit vẫn nguyên trạng; diff mới chỉ bổ sung log vòng đời, tùy chọn spawn, phép thử và báo cáo. Không thay checkpoint hay artifact lịch sử.
