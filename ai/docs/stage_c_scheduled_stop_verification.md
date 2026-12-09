# Stage C-SIM — xác minh dừng theo deadline và gate pilot Nav2

Ngày 2026-12-07. Branch feat/gazebo-policy-adapter, HEAD 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158.

## Quyết định

Lỗi phát lệnh qua deadline đã được xử lý và xác minh cho xung Gazebo có lịch. Pilot Nav2 đích gần vẫn **BLOCKED** bởi cổng sensor/TF và lease abort không ổn định ngay sau arm. Cấu hình pilot chưa gửi goal. PPO, SAC và benchmark held-out chưa chạy trong vòng này.

## Dừng có lịch

- Runner xác nhận cùng deadline CLOCK_MONOTONIC ở supervisor và watchdog trước khi cho phép xung. C++ chỉ mở dịch vụ khi watchdog chạy mode benchmark, yêu cầu robot đã arm với lệnh zero hợp lệ và chỉ nhận một deadline trong tương lai. Python chỉ bật parameter trong phiên kiểm thử đã chọn và không cho gia hạn.
- Supervisor ngừng cấp thêm lệnh nonzero trong 50 ms cuối trước deadline để hạn chế lệnh đang truyền. Tới deadline nó chốt zero. Watchdog kiểm tra deadline trong đường nhận lệnh và trong bước cập nhật của Gazebo, chốt và zero wheel targets ngay khi có bước xử lý. Sau deadline runner vẫn gửi stop có event ID và yêu cầu abort độc lập như trước.
- Ngưỡng watchdog 300 ms, stop 0,85 s, dwell 0,20 s theo thời gian mô phỏng và kiểm tra không có lệnh nonzero sau trigger vẫn được áp dụng. Tính năng này xác minh phép dừng định trước, chưa xác minh lại thời điểm phản ứng trước các lỗi ngẫu nhiên.
- Lần zero-only đầu giữ nguyên FAIL vì dùng sai trường phản hồi ROS. Sau sửa, cả hai owner cùng chốt deadline trong trace; zero-only PASS với độ dời và góc quay bằng zero. [Kết quả zero-only](../evidence/stage_c_scheduled_stop_20261207_01/zero_corrected/result.json).

| Xung 0,5 s | Trạng thái | Gazebo / odometry, từ deadline | Dịch chuyển còn lại tối đa | Góc quay còn lại tối đa |
|---|---|---|---|---|
| 0,02 m/s, thẳng | **PASS** | 12,385 / 50,828 ms | 0,340 mm | 0,000029 rad |
| 0,02 m/s, +0,04 rad/s | **PASS** | 4,913 / 30,420 ms | 0,380 mm | 0,000760 rad |
| 0,02 m/s, −0,04 rad/s | **PASS** | 12,519 / 61,326 ms | 0,360 mm | 0,000720 rad |

Cả ba phép thử có chuyển động tiền stop và đạt tiêu chí đo dừng cùng thời gian quan sát. Không có lệnh cuối khác zero sau deadline trong trace hay observer. [Tóm tắt toàn bộ run và latch timestamp](../evidence/stage_c_scheduled_stop_20261207_01/measured_run_summary.json). Lần FAIL cũ do publish sau trigger còn nguyên. [Trace cũ và thứ tự callback](stage_c_stop_trigger_ordering.md).

## Nav2 preflight và giới hạn của kết quả

- Nav2 zero-only với cấu hình ban đầu PASS. Đã sửa biểu diễn endpoint Gazebo thành chuỗi khi ghi JSON, thêm việc làm hỏng kết quả nếu export chứng cứ thất bại, và chặn lệnh nonzero Nav2 khi goal chưa được gửi. Lần kiểm tra sau sửa đã lưu đủ CSV. [Kết quả](../evidence/stage_c_scheduled_stop_20261207_01/nav2_zero_evidence/result.json).
- Pilot riêng dùng đích cách 0,60 m phía trước trên world validation hiện có, kiểm tra vùng đệm 0,258 m trên occupancy map và giới hạn 0,02 m/s / ±0,04 rad/s. Pilot nằm ngoài tập đánh giá đóng băng. [Plan và hash](../evidence/stage_c_scheduled_stop_20261207_01/nav2_pilot_plan.json).
- Gate zero-only pilot lần đầu FAIL trước arm vì ready marker đến 312,543 ms sau lúc runner báo timeout. Lần sửa giới hạn thời gian khởi tạo khi disarmed lên 5 s, kiểm tra boot ID, PID, thời gian tạo và heartbeat lease 250 ms. Lần sau qua handshake này. [FAIL trước arm](../evidence/stage_c_scheduled_stop_20261207_01/nav2_pilot_zero/result.json).
- Gate zero-only pilot lần sau FAIL trong cửa sổ sau arm ở scan_stale và map_odom_tf_invalid_or_unsynchronized. Tại thời điểm FAIL, scan ROS cũ 320,673 ms, TF map → odom cũ 313,126 ms. Khoảng giữa hai scan liên tiếp quanh lỗi là 350,960 ms ở Gazebo và 349,714 ms ở ROS. Cả hai chuyển từ simulation timestamp 15,80 lên 15,85 s. Điều này xác nhận khoảng trống xuất hiện ngay ở nguồn quan sát Gazebo. Chưa xác định phần tải renderer, CPU hoặc lập lịch nào gây ra khoảng trống. [Run lỗi](../evidence/stage_c_scheduled_stop_20261207_01/nav2_pilot_zero_recovered/result.json), [snapshot zero](../evidence/stage_c_scheduled_stop_20261207_01/nav2_pilot_zero_recovered/exception_stop_observation.json).
- Trong cùng run, abort độc lập ghi heartbeat_expired trong lời gọi arm Gazebo kéo dài 1,220 s. Tiến trình abort vẫn đang gọi dịch vụ sau khi đã quyết định dừng. Watchdog latch khoảng 1,084 s sau khi guard phát hiện hết heartbeat. Toàn bộ final command là zero và không có goal. Không có phép đo dừng từ trạng thái chuyển động cho run này. [Sự kiện abort](../evidence/stage_c_scheduled_stop_20261207_01/nav2_pilot_zero_recovered/independent_abort_events.jsonl).
- Runner nay từ chối renew sau khi phát hiện khoảng đứt lease ở tiến trình chính, kể cả sau thao tác ghi heartbeat chậm, và kiểm tra lại ngay trước cấp quyền gửi goal. Heartbeat sống dùng rename nguyên tử và bỏ đồng bộ đĩa cho riêng heartbeat. Stop trigger và log vẫn được ghi bền như trước. Chưa kiểm tra phiên Gazebo sau chỉnh sửa heartbeat cuối. Lỗi hiệu năng trong run vừa rồi chưa đủ thông tin để quy trách nhiệm cho fsync hoặc khâu cụ thể trong ROS/Gazebo.

Hai lỗi lịch sử 304,510 ms và 318,592 ms vẫn UNRESOLVED. Không có benchmark chính thức, training, hardware, commit, push hay merge. Cổng pilot cần đủ scan/TF, heartbeat và phản ứng abort trong cấu hình có Nav2 trước khi cho phép goal.

## Kiểm tra và Git

Hai build ROS độc lập PASS. Build không mang PATH Windows hoàn tất trong 13,4 s, lần có PATH Windows vẫn hoàn tất nhưng từng chờ ở p9_client_rpc. Điều này chưa chứng minh nguyên nhân của sensor stall. [Build](../evidence/stage_c_scheduled_stop_20261207_01/build.log), [Linux PATH build](../evidence/stage_c_scheduled_stop_20261207_01/build_linux_path.log), [hồi quy](../evidence/stage_c_scheduled_stop_20261207_01/pytest_final.log), [Git status](../evidence/stage_c_scheduled_stop_20261207_01/git_status.txt).
