# B03–B05 — Xác minh đường lệnh và supervisor

## Đường lệnh

`ros_policy_worker` nạp policy và chạy inference trong một tiến trình riêng. Worker chỉ tạo publisher `/cmd_vel_policy` kiểu TwistStamped. Header dùng frame `base_link` và thời gian monotonic cùng máy, lấy trước khi inference. Nó không phải timestamp ROS sim time. Candidate cũ vẫn mang tuổi gốc nếu worker bị kẹt rồi trả muộn.

`ros_command_supervisor` chạy tiến trình khác với timer STEADY_TIME 50 ms, không import Torch hay SB3. Supervisor nhận candidate và tự subscribe scan, odom, goal, clock. Nó kiểm tra TF không chờ tại timestamp sensor, gồm `base_link ← lidar_link` và `odom ← base_link`, pose đúng child frame, goal cùng frame và extrinsics phù hợp Xacro. Worker và supervisor dùng chung hàm đọc dữ liệu nhưng có subscriber, TF buffer, executor và clock riêng. Supervisor kiểm tra lại observation, clearance và giới hạn lệnh; nó là thành phần duy nhất trong tích hợp này tạo publisher Twist cho `/cmd_vel`. Bridge hiện có nhận Twist tại topic này rồi chuyển vào Gazebo.

Khởi động disarmed. Service `/policy_safety/arm` kiểm tra có một publisher tại mỗi đường lệnh và chỉ cho phép candidate mới sau thời điểm arm. Core vẫn yêu cầu feedback hợp lệ trước khi forward. `/policy_safety/emergency_stop` trả zero ngay trên callback và latch đến khi restart supervisor. Restart lại disarmed. Supervisor từ chối remap hai topic chỉ định, trả zero và disarm nếu phát hiện topology có thêm publisher. Đây là kiểm tra graph ROS, không chặn publisher ngoài hệ thống ghi thẳng vào topic. Cần cô lập graph và xác minh cơ chế cấp quyền phát cho controller trước B1.

## Phép thử

| Injection | Kết quả |
|---|---|
| Scan/odom cũ, sensor stamp đi lùi, clock ngừng tiến hoặc reset | PASS. Zero theo điều kiện freshness/epoch. |
| Pose/goal lệch frame, range NaN hoặc vật cản gần | PASS. Zero do invalid observation hoặc clearance. |
| Thiếu TF, lidar có offset XY, lookup không chờ | PASS. Fake buffer throw LookupException; không có sample usable. |
| NaN/Inf, quá bounds, lệnh lùi, sai frame hoặc thành phần không phẳng | PASS. Candidate bị bỏ hoặc đầu ra zero. |
| Policy inference bị block | PASS ngoại tuyến. Tiến trình worker thật bị chặn trong `predict` thứ hai. Supervisor chạy độc lập, trả zero ở tuổi candidate **0,302 s** trong suite cuối, khi worker vẫn bị chặn. Candidate đến muộn bị từ chối. |
| Emergency stop | PASS. Mock publisher nhận zero ngay, e-stop tiếp tục trả zero với candidate hợp lệ và từ chối re-arm. |
| Routing conflict, startup chưa arm, timer overrun | PASS. Zero, disarm khi route hoặc timer lỗi. Mock xác nhận worker và supervisor publish đúng hai topic, message type và steady timer. |
| Phục hồi sau lỗi | PASS. Candidate cũ trước fault không được dùng lại. Candidate mới, feedback hợp lệ có thể bắt đầu ramp từ zero. |

Tuổi candidate, clock và sensor mặc định 0,3 s. Skew scan–odom tối đa 0,15 s. Supervisor tự kiểm tra 0,25 m/s, 0,7 rad/s và giới hạn slew 0,12 m/s², 0,6 rad/s². Zero khi lỗi bỏ qua slew ở tầng phần mềm. 0,302 s là kết quả của phép thử watchdog với polling 10 ms, không phải thời gian dừng vật lý hay giới hạn scheduling/DDS đã đo. Cần deadman ở controller xử lý trường hợp supervisor hoặc bridge dừng. Không có bằng chứng braking hoặc ngắt robot live trong B0.

`pytest` chạy với ROS Jazzy đã source để load loại message thật. Transport và TF dùng mock. Worker bị chặn trong tiến trình Python riêng và trao đổi candidate qua pipe nội bộ. Không tạo publisher ROS thật trong phép thử. [Lệnh và log](prelive_integration_report.md)
