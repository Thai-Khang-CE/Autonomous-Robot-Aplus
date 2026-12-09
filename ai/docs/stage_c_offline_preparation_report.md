# Stage C-SIM: báo cáo chuẩn bị offline

Lưu ý: Đây là snapshot tại 2026-12-06. Cập nhật 2026-12-07: người dùng đã chốt protocol làm việc và cho phép Stage C-SIM trong Gazebo sau safety gate. Acceptance specification chính thức vẫn chưa xác minh. Benchmark motion vẫn chưa bắt đầu ở thời điểm snapshot; xem protocol hiện hành trước khi tiếp tục.

## Đã chuẩn bị

- Tạo bộ tổng hợp metric episode thuần Python tại [gazebo_benchmark_metrics.py](../src/robot_aplus_rl/gazebo_benchmark_metrics.py). Bộ này nhận dữ liệu đã ghi, không khởi chạy Gazebo, policy hay lệnh robot.
- Tách attempted run, valid navigation episode và infrastructure failure; collision episode rate tách với số contact events.
- Giữ safety abort là outcome hợp lệ; chỉ tính thời gian tới đích trên episode thành công.
- Tính mean/median path và time-to-goal, SPL theo đường tham chiếu khả thi đã tính footprint, độ bao phủ SPL, safety-event totals, outcome counts và Wilson 95% intervals theo protocol làm việc.
- Thêm 16 unit tests tổng hợp, YAML protocol và scenario manifest template chưa đóng băng.
- Cập nhật kiểm kê để phản ánh B1b limited technical PASS và các tiêu chí Stage C do người dùng gửi vẫn chưa được phê duyệt chính thức.

## Xác minh thực tế

| Kiểm tra | Kết quả |
| --- | --- |
| 16 test metric mục tiêu | PASS, log [pytest_metrics.log](../evidence/stage_c_offline_preparation/run_02/pytest_metrics.log) |
| 228 test ngoài `test_week10_protocol.py` | PASS, exit 0; xem [pytest log](../evidence/stage_c_offline_preparation/run_03/pytest_excluding_incompatible_week10.log). Ba test trong file bị loại khỏi lượt này. |
| Full pytest | FAIL/không đủ điều kiện collection: ba test Week 10 gặp incompatibility pandas yêu cầu NumPy ≥2.0.2 trong khi shim cần cho ROS/CV extension cung cấp NumPy 1.26.4. Xem [lượt đầu](../evidence/stage_c_offline_preparation/run_01/pytest_full.log) và [lượt có ROS setup](../evidence/stage_c_offline_preparation/run_02/pytest_suite_without_week10.log). Không cài hay thay dependency. |
| Python compile | PASS cho module và tests mới; lệnh được lưu trong run evidence sau khi hoàn tất kiểm tra cuối. |
| YAML parse | PASS; protocol vẫn ghi motion disabled và scenario manifest còn rỗng. [validator](../evidence/stage_c_offline_preparation/run_03/validate_offline_artifacts.py) |
| Static checks | PASS: py_compile, YAML/UTF-8/link/whitespace validator và git diff --check; mã thoát trong [exit_codes.txt](../evidence/stage_c_offline_preparation/run_03/exit_codes.txt). |
| ROS package build | NOT RUN trong lượt C0 này: lượt sửa chỉ thêm module metric offline và tài liệu/YAML, không sửa ROS/C++ trong lượt này. |
| Gazebo, Nav2, PPO/SAC navigation, training/benchmark | NOT RUN. |

Test full-scope trước khi xử lý môi trường thiếu Gymnasium cũng thất bại khi chạy lệnh thiếu venv path; đó là lỗi gọi môi trường, không phải test code. Full pytest sau đó xác nhận conflict NumPy/pandas ở ba test Week 10. Mọi lần thử được giữ trong thư mục evidence; không tính lượt excluded là PASS.

Môi trường dùng lại: Python 3.12.3, Gymnasium 1.4.0, Stable-Baselines3 2.9.2, ROS 2 Jazzy. Lệnh test mục tiêu nạp venv site-packages sẵn có và không cài đặt gì. Toàn bộ command/environment/exits lưu tại [run_03](../evidence/stage_c_offline_preparation/run_03/).

## Điều kiện còn mở trước motion

1. Tìm/duyệt nguồn acceptance spec Stage C, approver, phạm vi pilot và các ngưỡng.
2. Chốt goal tolerance, goal hold, timeout, collision/contact, route reference, scenario splits/seeds, checkpoint hashes và giới hạn sensor/actuator.
3. Duyệt riêng Stage C motion, rồi mới freeze manifest và khởi chạy một pilot bị giới hạn.
4. Giải quyết hoặc chấp nhận tường minh hạn chế môi trường của ba test Week 10 trước khi gọi full suite PASS.
5. Đo độc lập việc abort latch dưới tải dự kiến; checklist Stage C ghi rõ đây vẫn là việc cần làm.

Không có tỷ lệ điều hướng, collision rate hay benchmark Gazebo nào được tạo bởi lượt chuẩn bị này. Kết quả cũ B1b chỉ xác nhận chuyển động ngắn và dừng trên fixture; PPO/SAC chưa đạt goal.
