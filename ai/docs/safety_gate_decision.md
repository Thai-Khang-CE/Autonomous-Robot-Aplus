# B26–B30: quyết định cổng an toàn

| Task | Trạng thái | Bằng chứng |
|---|---|---|
| B26 · Kiểm kê/bảo toàn | **PASS** | Đọc AGENTS, diff B1a+ chưa commit, watchdog, supervisor, bridge, báo cáo và raw CSV. Không xóa/sửa checkpoint, Overleaf hay log lịch sử. |
| B27 · Hai đồng hồ | **PASS** | [Báo cáo pause](pause_resume_timing_report.md) tách pause wall, wall hoạt động và simulation time; giải thích FAIL 1,124 s cũ và FAIL 2,240 s khi dùng Ruby CLI. Giữ ngưỡng 0,85 s. |
| B28 · Hết hạn/re-arm/pause | **PASS trong fixture** | Candidate monotonic ≤0,3 s; downstream status một chiều làm mất arm khi pause/lỗi/mất status; sensor/TF/clock mới và ROS+Gazebo arm riêng. Hai lượt pause cuối PASS: 0,221 và 0,212 s wall; không lệnh ROS nonzero sau resume. |
| B29 · Dừng góc | **PASS trong fixture** | Bốn fault đều có vận tốc góc thật và dừng theo odom lẫn pose. Cực đại 0,341 s, 0,010256 rad, dưới 0,85 s và 0,03 rad. [Số đo](angular_stop_verification.md). |
| B30 · Hồi quy/review | **PASS** | Colcon hai package exit 0. Lệnh timeout 150s python -m pytest -o addopts= -p no:cacheprovider -q: **123 passed in 45,05 s**, exit 0. [Log](../evidence/safety_gate/pytest_final_123.log). Git diff và file mới được kiểm tra trước commit. |

**Quyết định:** PASS cho qualification **giới hạn**: xung tiến 0,025 m/s và quay đơn chiều 0,05 rad/s trong fixture có tường, với supervisor, watchdog và abort ngoài. FAIL lịch sử được giữ nguyên; đường service nhanh và các lượt chạy lại đạt cùng ngưỡng, không nới tiêu chí. Kết quả không mở quyền chạy B1b hoặc policy closed loop.

Sửa chính: trạng thái watchdog được bridge một chiều từ Gazebo sang ROS; supervisor hủy arm khi không còn trạng thái an toàn hoặc status cũ quá 0,3 s, và chỉ nó phát /cmd_vel. Arm cần scan/odom/TF/clock mới, tick chạy cần sensor nhận sau arm, candidate phải mới. Watchdog chỉ cho quay chậm ở fixture, chặn yaw 0,12 rad, bán kính XY 0,09 m và arm 2 s.

Raw stdout, launch/watchdog/supervisor logs, CSV pose/odometry/command, thời gian service, build và pytest nằm trong [evidence](../evidence/safety_gate/); SHA256SUMS chứng thực bản sao byte từ safety_gate_evidence ngoài repo. Failure attempts khác vẫn lưu trong thư mục nguồn, không bị ghi đè.

**NOT RUN:** PPO/SAC tự điều khiển, điều hướng vòng kín, training, benchmark, hardware, quay âm, tiến-quay phối hợp và latency khi tải máy khác. Cần phê duyệt riêng và kiểm chứng mở rộng trước B1b.
