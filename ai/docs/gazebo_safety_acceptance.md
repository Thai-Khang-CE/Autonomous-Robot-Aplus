# Stage B1a+ — Chấp nhận an toàn chuyển động

Nhánh `feat/gazebo-policy-adapter` xuất phát từ `a19ed28`. Main giữ nguyên `063012aa6fc618045ee6b0875ef1aaf56db14306`. Đã kiểm tra code watchdog, ROS supervisor, bridge, URDF/SDF, báo cáo Stage A/B0/B1a và log zero-command trước khi sửa.

| Task | Trạng thái | Bằng chứng |
|---|---|---|
| B20 · Kiểm kê | PASS | Checkout sạch ban đầu. Xác nhận public command route qua bridge, watchdog trong simulator, DiffDrive ở topic guarded riêng. |
| B21 · LaserScan | PASS | Quy ước +Inf opt-in. Empty world 360 no-return. Fixture 360 return hữu hạn và max sai số 5,791 mm so với hình học. Các input không an toàn vẫn bị loại trong test. [LaserScan](laser_scan_validation.md) |
| B22 · Preflight | PASS | Một publisher ở từng đường lệnh, e-stop trực tiếp không qua ROS, cả hai wheel targets zero, fixture được fingerprint. Khóa simulator ≤0,03 m/s, yaw rate 0, 2 s và bán kính XY 0,09 m. |
| B23 · Dừng từ chuyển động | PASS trong fixture | Bốn lần pulse có vận tốc thật từ odom và pose. Candidate timeout, SIGKILL supervisor, SIGKILL bridge và e-stop đều dừng. Cực đại 0,396 s và 7,18 mm, dưới 0,85 s và 40 mm đã đặt trước. [Bảng số đo](motion_stop_verification.md) |
| B24 · Pause/resume | PASS chống tái kích hoạt · FAIL nếu tính cả pause vào deadline | Candidate cũ phát lại không làm bật target. Dịch chuyển sau latch tối đa 0,023 mm. Khoảng wall-time gồm pause/resume tới odom ổn định là 1,124 s, vượt 0,85 s. |
| B25 · Hồi quy | PASS | Hai package colcon build. **119 pytest passed, 16,64 s**. Gymnasium và SB3 checker PASS. |

## Lệnh và log

- `colcon --log-base …/build-log build --base-paths repo/src --build-base …/build --install-base …/install`: exit 0. Build và install ở thư mục evidence riêng.
- `timeout -k 12s 50s python ai/scripts/qualify_gazebo_stop.py --phase <phase> --output <dir> --preflight <fingerprint>`: empty scan, preflight và bốn moving-stop faults exit 0. Probe pause live exit 1 ở assertion timing. Phân tích CSV riêng exit 0 cho chống tái kích hoạt và lưu phép đo timing FAIL.
- `timeout 150s python -m pytest -o addopts= -p no:cacheprovider -q` với ROS Jazzy đã source, `PYTHONPATH` trỏ `ai/src`, `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` và interpreter Poetry có sẵn. Exit 0.
- `timeout 90s python ai/scripts/check_environment.py --output …/environment.json`: exit 0. Log đầy đủ trong `~/robot_aplus_ws/motion_safety_evidence/`.

**NOT RUN:** PPO, SAC, closed-loop navigation, tuning, training, benchmark, quay hoặc phanh ở tốc độ khác, và hardware. Dừng ở B1a+. Kết quả chỉ áp dụng xung tiến ngắn trong fixture xác minh. Trước MDP reset hoặc closed loop cần kiểm tra phạm vi vận tốc quay, tính nhất quán của timing/clock, và giới hạn latency pause/resume nếu yêu cầu wall-time đó áp dụng. Quyền phát trong lượt chạy được kiểm tra bằng topology và domain/partition cô lập. Không có ACL Gazebo Transport mới.
