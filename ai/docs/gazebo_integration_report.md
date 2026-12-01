# Báo cáo Stage B1 — Controlled Gazebo Integration

Nhánh `feat/gazebo-policy-adapter`, xuất phát từ commit Stage B0 `bf9182d`. Main giữ ở `063012aa6fc618045ee6b0875ef1aaf56db14306`. Đã đọc báo cáo Stage A/B0, lệnh/tệp evidence và source launch, bridge, control. Không sửa checkpoint, kết quả nghiên cứu lịch sử hoặc Overleaf.

| Task | Trạng thái | Kết quả |
|---|---|---|
| B13 | PASS | Đã kiểm tra sạch branch, lịch sử Stage A/B0, báo cáo và code thực tế. |
| B14 | PASS trong môi trường cô lập | Một publisher tại ROS final, Gazebo public input và Gazebo private DiffDrive input. |
| B15 | PASS zero-only | ROS/DDS và Gazebo Transport truyền Twist zero trong bốn ca. |
| B16 | PASS phân tích | DiffDrive 8.15.0 giữ target, không thấy timeout trong đường lệnh đã rà. |
| B17 | PASS zero-only | Thêm watchdog trong simulator, lease steady 300 ms, latch và zero wheel targets. Build đủ hai package. |
| B18 | PASS lỗi đường lệnh zero-only, giới hạn bằng chứng với invalid/stale | SIGKILL supervisor/bridge, pause/resume và emergency stop đã chạy trong Gazebo. Kiểm thử stale/invalid ngoại tuyến PASS. Probe live dùng hai candidate invalid/stale zero và không cô lập được nhánh từ chối. |
| B19 | PASS cho trạng thái đứng yên, NOT RUN cho chuyển động | Entity wheel setpoints zero, Gazebo pose đứng yên và odom trùng trong dung sai. Mapping động lực học và các giới hạn khi chuyển động chưa đo. |

**Cổng B1b chưa đạt.** Dừng sau B1a. Simulator giữ chế độ zero-only. Chưa có bằng chứng downstream dừng từ một lệnh chuyển động thật, và baseline hiện trả toàn bộ `+Inf`. [Đường lệnh](ros_command_path_verification.md) · [Kiểm chứng dừng](downstream_stop_verification.md) · [Trạng thái điều hướng](controlled_navigation_results.md)

## Lệnh và kết quả

- Build tại workspace ngoài repo bằng `colcon --log-base …/build-log build --base-paths repo/src --build-base …/build --install-base …/install`. Hai package build thành công, exit 0.
- Chạy `timeout -k 12s 65s python ai/scripts/verify_gazebo_command_path.py --phase <phase> --output <dir>` cho `supervisor_loss`, `bridge_loss`, `pause`, `emergency_stop`. Bốn ca cuối exit 0. Một lần bridge probe ban đầu exit 1, sau đó đã khắc phục cách warm-up và chạy lại.
- Chạy `timeout 150s python -m pytest -o addopts= -p no:cacheprovider -q` với Jazzy đã source, interpreter Poetry có sẵn, `PYTHONPATH` trỏ source nhánh và `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`. **117 passed, 12,91 s**, exit 0.
- Raw evidence trong `~/robot_aplus_ws/stage_b1_evidence/`. Bao gồm build log, bốn phase logs, telemetry watchdog, Gazebo Twist echo, pose trước/sau và pytest log.
