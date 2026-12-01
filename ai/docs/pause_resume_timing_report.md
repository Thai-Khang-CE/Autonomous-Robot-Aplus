# B26–B28: thời gian pause/resume và re-arm

## Đồng hồ và ngưỡng

Probe ghi monotonic wall-clock từ Python và steady-clock từ watchdog trên cùng máy WSL; CSV Gazebo ghi cả wall và simulation time. Odometry dùng simulation stamp của DiffDrive và thời điểm nhận bằng monotonic. Mẫu odometry đầu sau resume có thể bao trùm đoạn trước pause. Vì vậy thời gian pause được chặn giữa bản ghi cuối có sim time đứng yên và bản ghi đầu có sim time tăng.

Ngưỡng B1a+ **giữ nguyên**: từ lúc yêu cầu fault đến khi odometry và pose dừng ổn định ≤ **0,85 s wall**; vận tốc tịnh tiến ≤ **0,003 m/s** trong ≥ **0,20 s simulation time**; dịch chuyển sau fault ≤ **0,04 m**. Thời gian wall hoạt động sau khi trừ khoảng pause và simulation time chỉ để phân tích nguyên nhân, không thay cho phép so 0,85 s.

## Nguyên nhân FAIL lịch sử

Lượt B1a+ trong thư mục ngoài repo motion_safety_evidence/pause_resume_verified: watchdog latch ở wall **9104,226169 s**, sim **8,897 s**. Sim time đứng yên tới ít nhất **9105,299605 s** và đã tiến ở **9105,320255 s**: pause dài **1,073436–1,094086 s**. Odometry ổn định ở **9105,350605 s**. Latch tới ổn định **1,124436 s > 0,85 s (FAIL)**; wall hoạt động sau latch chỉ **0,030350–0,050999 s**. Mẫu odometry đầu sau resume là 0,0175 m/s nhưng cắt qua ranh giới pause; mẫu kế tiếp ~2,24×10⁻¹² m/s. Pose sau latch đổi tối đa 0,023 mm.

Lượt với Ruby CLI [run4](../evidence/safety_gate/pause_resume_run4.log): fault tới latch **1,289260 s**, pause **0,876612–0,897708 s**, tổng fault tới odometry ổn định **2,240305 s (FAIL)**. Wall hoạt động sau trừ pause vẫn **1,342597–1,363693 s**; overhead khởi động CLI là nguyên nhân thứ hai. JSON raw của harness cũ in pass=true dù pause_wall_deadline_met=false: đây là lỗi gắn nhãn, **kết luận đúng là FAIL**. Harness hiện in pass=false và exit khác zero nếu ngưỡng không đạt.

## Sửa và chạy lại

Probe dùng Python binding Gazebo Transport có sẵn cho arm, pause/resume và e-stop. Tiến trình abort ngoài vẫn độc lập. Candidate được đóng dấu monotonic trước suy luận; supervisor từ chối candidate quá 0,3 s, trước arm, hoặc cũ hơn lần trước. Bridge một chiều đưa trạng thái watchdog về ROS; pause, lỗi hoặc status quá 0,3 s đều hủy arm và đưa /cmd_vel về zero. ROS arm yêu cầu route độc quyền, downstream zero_only mới, scan/odom/TF/clock hợp lệ. Tick đầu sau arm đòi scan và odom nhận **sau arm**; candidate cũng phải tạo sau arm. Watchdog chỉ nhận arm riêng khi zero mới; sau pause nó latch cho tới phiên simulator mới.

| Lượt cuối | Tốc độ odom / Gazebo trước fault | Pause wall | Fault → odom ổn định wall | Wall hoạt động trừ pause | Sim latch → odom ổn định | Quãng đường sau fault Gazebo / odom | Kết quả |
|---|---:|---:|---:|---:|---:|---:|---|
| [status](../evidence/safety_gate/pause_resume_status.log) | 0,02346 / 0,02293 m/s | 0,108997–0,130519 s | **0,220777 s** | 0,090258–0,111780 s | 0,028 s | 0,350 / 0,296 mm | **PASS** |
| [final](../evidence/safety_gate/pause_resume_final.log) | 0,02298 / 0,02486 m/s | 0,094450–0,114706 s | **0,211633 s** | 0,096927–0,117183 s | 0,037 s | 0,181 / 0,567 mm | **PASS** |

Cả hai lượt có wheel targets zero sau latch; pose sau latch lệch tối đa **0,023 mm**. Lượt final phát lại candidate cũ sau resume. [CSV lệnh](../evidence/safety_gate/pause_resume_final/supervisor_commands.csv) ghi **0 lệnh ROS nonzero sau resume**; log supervisor ghi downstream_stop. Odometry sau resume gần zero; tiếp tục quan sát **0,34 s simulation time**. Hai lần PASS mới không xóa FAIL lịch sử.

## Lệnh và giới hạn

Trong WSL, source ROS Jazzy và overlay safety_gate_evidence/install; đặt ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST, một ROS_DOMAIN_ID và GZ_PARTITION riêng mỗi lượt, PYTHONPATH trỏ ai/src. Lệnh: timeout -k 12s 65s python ai/scripts/qualify_gazebo_stop.py --phase pause_resume --output DIR --preflight approved_fixture.json. Hai lượt cuối exit 0. Raw CSV/log và checksum ở [evidence](../evidence/safety_gate/).

**NOT RUN:** pause khi quay, clock reset, jitter/tải máy khác, PPO/SAC và phần cứng. Đây chỉ là phép đo trong fixture ở vận tốc đã nêu.
