# B62: quyết định cổng Clock Epoch & Re-arm

**KHÔNG CHẤP NHẬN cổng re-arm; dừng trước SAC motion.** Không có lệnh nonzero nào được phép phát trong lượt này.

| Yêu cầu | Trạng thái | Chứng cứ |
|---|---|---|
| Một nguồn sim clock trong fixture | PASS | /world/aplus/clock và ROS /clock mỗi bên 1 publisher; bridge GZ_TO_ROS |
| Reset thế giới làm epoch đổi | PASS | reset all và time_only có Gazebo clock về 0; epoch tăng ngay cả khi ROS subscriber không thấy bước lùi |
| Supervisor thật từ chối arm ngay sau reset | PASS | trace_ready: arm epoch 0 accepted=True, sau reset epoch 2 accepted=False, clock_pending=True, has_inputs=False |
| Không phát lệnh nonzero | PASS trong fixture có supervisor | final_commands.csv: 30 lệnh, tất cả zero; trace reset độc lập không có /cmd_vel owner |
| Xóa scan/odom/TF/goal cũ | PASS unit; kiểm tra ROS trực tiếp chưa đầy đủ | test_clock_epoch.py; supervisor log has_inputs=False sau reset |
| Candidate cũ không được chấp nhận sau re-arm hợp lệ | NOT RUN | Không có re-arm hợp lệ sau reset để kiểm DDS stale |
| Re-arm hợp lệ với supervisor thật trong epoch mới | FAIL / BLOCKER | Gazebo watchdog status publisher 1 → 0 sau cả hai kiểu reset; downstream không thể xác nhận an toàn |
| Clock rewind, pause/resume, stale DDS, bridge/worker restart | NOT RUN trong lượt này | Dừng tại blocker bắt buộc; B51–B56 đã có unit/duplicate-clock trace |
| Hồi quy Python | PASS | 145/145 pytest |
| Build ROS | PASS | robot_aplus_description và robot_aplus_simulation build thành công |

Lệnh thực tế: PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=ai/src:$PYTHONPATH /home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/bin/python -m pytest -q ai/tests; colcon --log-base /home/nvviet05/robot_aplus_ws/clock_rearm_evidence/colcon_log build --base-paths src --packages-select robot_aplus_description robot_aplus_simulation --build-base /home/nvviet05/robot_aplus_ws/clock_rearm_evidence/build --install-base /home/nvviet05/robot_aplus_ws/clock_rearm_evidence/install; python3 ai/scripts/trace_clock_prearm.py --reset --output PATH; python3 ai/scripts/trace_clock_prearm.py --reset-time-only --output PATH; python3 ai/scripts/verify_clock_rearm.py --output PATH. ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST, ROS_DOMAIN_ID riêng và GZ_PARTITION=robot_aplus_qualification_* được đặt cho mỗi fixture.

Bước cần thiết trước khi mở cổng: xác định vòng đời robot và watchdog trong Gazebo world reset, thiết kế quy trình reset/respawn hoặc khôi phục downstream có xác nhận độc lập, rồi kiểm tra arm lại với scan, odom, TF, goal và candidate mới trên supervisor thật. Không nới clock validation hay stop threshold 0,85 s. Không push, merge, thay đổi main, Overleaf, checkpoint hoặc chạy PPO/SAC.

## Git sau kiểm chứng

Nhánh feat/gazebo-policy-adapter; HEAD ac19312596b63a0e2b01876a0278751267a72133. Không tạo commit, push hoặc merge trong lượt này. Trạng thái từ git status --porcelain=v1:

    M .gitattributes
    M ai/scripts/trace_clock_prearm.py
    M ai/src/robot_aplus_rl/ros_command_supervisor.py
    ?? ai/docs/clock_epoch_integration.md
    ?? ai/docs/clock_rearm_acceptance.md
    ?? ai/docs/supervisor_rearm_verification.md
    ?? ai/evidence/clock_epoch_integration/
    ?? ai/scripts/verify_clock_rearm.py

git diff --check PASS; 49 tệp bằng chứng khớp SHA256SUMS. Không có checkpoint, Overleaf hoặc tệp nhị phân mới trong diff.
