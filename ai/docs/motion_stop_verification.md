# B22–B24 — Kiểm chứng dừng từ chuyển động trong Gazebo

## Thiết lập và cổng trước khi chạy

Fixture `motion_safety_fixture.sdf` có bốn tường, robot ở origin và đường truyền qua supervisor. Harness phát xung tiến **0,025 m/s** lên `/cmd_vel_policy`, góc 0, không nạp PPO/SAC. Simulator chỉ cho arm ở fixture sau khi nhận zero mới, với giới hạn riêng 0,03 m/s, góc 0, cửa sổ arm 2 giây và biên XY 0,09 m. Các world thông thường giữ zero-only. Watchdog dùng lease steady 300 ms và latch lỗi. Một tiến trình ngoài hẹn giờ gọi Gazebo Transport e-stop sau 2,6 giây, độc lập với worker/supervisor/ROS bridge. Launch và probe cũng có timeout ngoài.

Preflight xác nhận trên từng route đúng một publisher và e-stop trực tiếp trong Gazebo phản hồi, latch và ghi hai wheel targets zero khi dữ liệu sẵn sàng. Harness yêu cầu fingerprint trùng của plugin, SDF và Xacro trước mỗi lượt chuyển động. Mỗi lượt dùng ROS discovery LOCALHOST, domain mới và Gazebo partition riêng. Config bridge giữ nguyên, có thêm bridge đọc odometry một chiều, remap sang `/qualification/odometry`, để giữ phép đo sau khi SIGKILL bridge chính. Không có đường lệnh qua bridge đo.

## Tiêu chí và phương pháp đo

- Chứng minh vận tốc khác zero ngay trước fault ở **cả** odometry và vận tốc suy ra từ pose Gazebo. Ngưỡng chuyển động tối thiểu 0,008 m/s. Xung chỉ giữ thêm 0,16 giây sau khi odom vượt 0,014 m/s để có đủ mẫu.
- Các ca timeout/mất tiến trình/e-stop phải xuống dưới 0,003 m/s, ổn định ít nhất 0,20 s thời gian mô phỏng. Với pose Gazebo, đoạn ổn định phải có wheel targets zero và biên dịch chuyển ≤0,0006 m trong cửa sổ quan sát. Thời gian từ lúc tiêm lỗi đến đầu cửa sổ dừng ≤0,85 s wall và quãng đường sau lỗi ≤0,04 m ở mỗi nguồn. Các ngưỡng này được đặt trước chuyển động.
- Gazebo watchdog đọc world pose của entity thực trong simulator. Odometry lấy từ DiffDrive qua tuyến đọc riêng. Thời gian theo monotonic cùng máy, pose Gazebo có timestamp simulator; vận tốc odom thuộc một cửa sổ lấy mẫu, không phải vận tốc tức thời.

## B23 — Bốn fault độc lập

| Fault | Tốc độ trước lỗi, odom / Gazebo (m/s) | Thời gian dừng, Gazebo / odom (s) | Dịch chuyển sau lỗi, Gazebo / odom (mm) | Bằng chứng quyết định |
|---|---:|---:|---:|---|
| Candidate timeout | 0,0250 / 0,0250 | 0,312 / 0,334 | 4,03 / 4,05 | PASS. Supervisor chuyển sang `stale_command`, watchdog vẫn `leased` nhận zero. |
| SIGKILL supervisor | 0,0232 / 0,0244 | 0,292 / 0,314 | 3,91 / 4,14 | PASS. Watchdog `expired` và setpoints zero. |
| SIGKILL bridge chính | 0,0250 / 0,0250 | 0,280 / 0,301 | 7,18 / 6,98 | PASS. Watchdog `expired`. Bridge chỉ đo odom vẫn hoạt động. |
| E-stop trực tiếp Gazebo | 0,0250 / 0,0250 | 0,369 / 0,396 | 6,43 / 6,40 | PASS. Tiếp tục gửi candidate trong khi gọi e-stop để tách nguyên nhân. Watchdog latch `emergency_stop`. |

Tốc độ odom cuối ở cả bốn ca bằng zero trong dung sai. Thời gian e-stop tính từ lúc tạo yêu cầu Transport, bao gồm cả overhead client. 0,396 s và 7,18 mm là cực đại quan sát trong bốn fault thử với xung này, không phải giới hạn được bảo đảm cho Gazebo ở tốc độ khác.

## B24 — Pause/resume

**PASS chống tái kích hoạt, FAIL chỉ tiêu wall-time 0,85 s nếu áp dụng cho cả khoảng pause.** Lượt chạy đồng bộ nhất lưu `pause_resume_verified/`. Probe pause khi robot đang chạy, giữ latch, đợi timestamp candidate cũ hơn 330 ms và phát lại candidate đó sau resume. Tất cả wheel targets sau latch bằng zero. Pose Gazebo chỉ lệch tối đa **0,023 mm**. Quan sát được 0,36 s thời gian mô phỏng sau resume. Mẫu odom đầu tiên có 0,0175 m/s từ khoảng lấy mẫu cắt qua pause. Từ mẫu kế tiếp, vận tốc xuống khoảng 2,24×10⁻¹² m/s và giữ dưới ngưỡng 0,003 m/s. Đây là dữ liệu dừng, không quan sát thấy lệnh cũ gây chuyển động trở lại.

Khoảng wall-time từ latch tới odom ổn định là **1,124 s**, bao gồm thời gian simulator bị pause và overhead resume. Probe ban đầu thoát 1 ở phép so thời gian đó. Một lượt khác không arm được vì lease hết hạn khi còn đứng yên; simulator từ chối arm và không chuyển động. Phân tích lại hai CSV của lượt `pause_resume_verified` bằng `verify_pause_no_restart` thoát 0 và giữ `pause_wall_deadline_met=false`. Raw log là `pause_reanalysis.log`. Không chạy thêm pulse chỉ để làm ngắn thời gian pause.

## Bằng chứng

Lệnh `timeout -k 12s 50s python ai/scripts/qualify_gazebo_stop.py --phase <phase> --output <dir> --preflight <fingerprint>`. Lưu stdout, fault/service, watchdog, `gazebo_pose.csv`, `odometry.csv` và `supervisor_commands.csv` trong `~/robot_aplus_ws/motion_safety_evidence/`. Dữ liệu cấu hình và lệnh tổng hợp không được dùng làm benchmark.
