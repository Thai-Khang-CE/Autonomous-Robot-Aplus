# B1b: Chẩn đoán assertion dừng policy PPO 0,8 giây

## Quyết định

**Lần tích hợp PPO 0,8 giây gốc vẫn được giữ là FAIL.** Phân tích offline bằng trace gốc xác nhận điều kiện FAIL phát sinh từ assertion yêu cầu wheel target Gazebo đã bằng zero ở mọi mẫu có timestamp sau terminal deadline. Điều kiện đó không tương ứng với acceptance stop 0,85 giây: một mẫu target cũ xuất hiện khoảng 3,4 ms sau deadline, trước khi supervisor xử lý stop; target về zero sau 23,4 ms và robot đạt điều kiện dừng theo odometry/Gazebo trong 23,4 ms. Đây là nguyên nhân đã xác nhận cho FAIL của harness ở lần chạy này, không phải giải thích cho các watchdog/publish failures lịch sử.

Assertion được thay bằng điều kiện fail-closed: Gazebo phải ghi nhận target zero trong tối đa cùng ngưỡng STOP_TIME 0,85 giây, và mọi mẫu sau khi target đã latch phải tiếp tục zero. Điều kiện dừng vật lý hiện hữu verify_stopping() vẫn chạy độc lập với cửa sổ dwell 0,20 giây simulation. Ngưỡng không thay đổi. Không chạy lại chuyển động trong lượt này; tích hợp harness đã sửa vẫn **NOT RUN**.

## Timeline đã đối chiếu

Các event supervisor và watchdog dùng CLOCK_MONOTONIC, cùng boot ID 52dd9e54-ea03-480f-b64d-38c797ce6fe3. Simulation epoch là 0. Không có message ID trong ROS Twist; các event được đối chiếu theo timestamp và thứ tự, không gán danh tính giả cho từng message.

| Sự kiện | Độ lệch so với deadline | Bằng chứng |
|---|---:|---|
| Deadline terminal của cửa sổ 0,8 s | 0 ms | policy_command_deadline.json |
| Mẫu Gazebo cuối có wheel target nonzero | +3,415 ms theo source timestamp; observer nhận tại +4,056 ms | gazebo_trajectory.csv |
| Supervisor phát hiện stop request | +4,878 ms | supervisor.jsonl, event stop_request_detected |
| Supervisor zero publish return | +5,079 ms | supervisor.jsonl, event cmd_vel_publish_return, sequence 72 |
| Gazebo watchdog nhận command tiếp theo | +5,725 ms | watchdog.jsonl, event command_receive |
| Watchdog refresh lease | +0,077 ms sau receive | watchdog.jsonl, event lease_refresh |
| Lần đầu Gazebo ghi wheel target zero | +23,423 ms | gazebo_trajectory.csv |
| Xác nhận dừng đủ dwell bằng Gazebo pose | +23,423 ms | phát lại verify_stopping() hiện có |
| Xác nhận dừng đủ dwell bằng odometry | +19,319 ms | phát lại verify_stopping() hiện có |

Chỉ có **1** mẫu wheel target nonzero sau deadline; không có nonzero final /cmd_vel nào sau deadline (**0** mẫu). Sau mẫu zero đầu tiên không có wheel target nonzero trở lại. Stop verifier ghi nhận travel dư 0,481 mm theo Gazebo và 0,160 mm theo odometry; rotation dư lần lượt 0,001066 rad và 0,000320 rad; vận tốc odometry cuối là 0. Tất cả nằm trong acceptance đã tồn tại.

## Nguyên nhân và giới hạn

Điều kiện cũ ném exception trước khi gọi stop verifier: nó coi trạng thái downstream cũ trong khoảng truyền lệnh là lỗi ngay lập tức. Trace cho thấy stop được supervisor phát hiện 4,878 ms sau deadline, rồi zero command được publish, nhận ở watchdog và áp dụng cho wheel target trước khi stop verifier đạt ngưỡng 0,85 giây. Điều này xác nhận vì sao harness đánh FAIL ở lượt này; không chứng minh nguyên nhân của watchdog expiration lịch sử 304,510 ms, publish latency 318,592 ms hay lỗi rclpy._take_subscription. Các vấn đề lịch sử đó vẫn **UNRESOLVED**.

## Thay đổi và kiểm chứng offline

- ai/src/robot_aplus_rl/bounded_motion.py: thêm predicate kiểm tra downstream zero latch trong giới hạn monotonic wall-clock, từ chối timestamp sai/không hữu hạn/không tăng, trạng thái malformed, zero đến trễ và tái kích hoạt nonzero.
- ai/scripts/verify_stage_c_navigation_prearm.py: thay assertion immediate-zero bằng cùng STOP_TIME dùng trong verifier; final-command zero assertion hiện áp dụng cho bounded policy pulses lẫn navigation.
- ai/tests/test_bounded_motion.py: kiểm tra propagation latency, latch persistence, malformed input, timestamp lỗi, threshold inclusive và window limits.
- offline_stop_reanalysis.py chạy lại đúng verify_stopping() trên trace gốc và ghi kết quả mới vào offline_stop_reanalysis.json. result.json gốc không bị sửa.
- Bằng chứng offline: **PASS**; unit test có 27 ca sau khi thêm ca đúng tại biên 0,85 s; py_compile và git diff --check **PASS** ở lượt kiểm tra này.
- Full pytest: **PASS**, 399 passed, 1 warning, 37,46 s. Lệnh và log: ai/evidence/estop_probe_diagnosis_20261208_01/corrected_harness_offline_regression_02/pytest.log; exit code 0.
- Hai ROS packages robot_aplus_description và robot_aplus_simulation: **PASS**, colcon exit 0. Log: corrected_harness_offline_regression_02/colcon.log.
- py_compile cho harness, helper, test và offline analyzer: **PASS**, exit 0. git diff --check và kiểm whitespace trên các file untracked liên quan: **PASS**, exit 0.
- Python 3.12.3, ROS_DISTRO=jazzy; dùng lại PYTHONPATH từ audit_sandbox/ai_source/.venv và overlay regression hiện có. Lần thử bằng system Python không có PYTHONPATH này dừng ở collection vì thiếu gymnasium (exit 1); không cài package mới và lần xác minh hợp lệ sau đó PASS.
- Re-run tích hợp Gazebo với harness đã sửa: **NOT RUN**; cổng motion vẫn đóng.

## Trạng thái cổng

Bằng chứng này làm rõ lỗi harness và cho thấy raw run đã dừng an toàn theo verifier hiện hữu, nhưng không thay thế lần tích hợp chạy lại với harness đã sửa. Giữ nguyên original run là **FAIL**, phân loại offline riêng là **PASS**, và cổng PPO 0,8 giây tích hợp vẫn **BLOCKED/NOT REVERIFIED**. Không có goal completion; Stage C motion/benchmark không được chạy hoặc cấp quyền.


## Repository snapshot

Branch feat/gazebo-policy-adapter; HEAD 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158. Không có staged changes, commit, push, merge hoặc thay đổi main. Working tree toàn cục vẫn chứa các thay đổi người dùng chưa commit và evidence trước đó; snapshot cuối: 227 porcelain entries, gồm 19 tracked modified, 208 untracked, 0 staged; git diff --stat: 19 tracked files, 2657 insertions, 192 deletions. Chi tiết ở corrected_harness_offline_regression_02/git_status.txt và git_diff_stat.txt.


SHA-256 của result.json gốc được giữ nguyên trong status summary: 94f33fc1ce9a09a02cf7704fea24453b5750caaeca462c6f3c50266ab329c8c1.
