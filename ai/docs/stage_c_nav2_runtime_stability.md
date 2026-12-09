# Stage C-SIM — độ ổn định runtime Nav2

Ngày 2026-12-07. Branch feat/gazebo-policy-adapter, HEAD 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158.

**Quyết định:** gate pilot vẫn **BLOCKED**. Bốn phiên cô lập dùng cấu hình pilot đích gần, chỉ phát zero và yêu cầu cửa sổ quan sát 15 s. Tất cả đều FAIL trước khi cấp goal. Ba phép dừng có lịch ở vòng trước giữ nguyên PASS theo đúng phạm vi đã đo.

| Run | Kết quả thực tế |
|---|---|
| baseline_zero | FAIL trước arm. CLI kiểm tra trạng thái AMCL hết hạn nhiều lần dù log Nav2 ghi AMCL đang kích hoạt. |
| native_lifecycle_zero | GetState trực tiếp xác nhận trạng thái active; FAIL trước arm khi CLI truy vấn guarded command topic hết hạn 3 s. |
| native_endpoints_zero | FAIL trước arm. Lifecycle manager Nav2 báo async_send_request failed cho behavior_server/get_state rồi hủy bringup. Các dịch vụ GetState quan sát được ba node chưa active. |
| llvmpipe_two_zero | GetState và quyền sở hữu endpoint PASS. Cả supervisor và watchdog arm với zero. FAIL ở scan_stale, không đạt cửa sổ quan sát. |

Mọi phiên đều có 0 goal và 0 lệnh cuối nonzero. Raw kết quả, tài nguyên, scan, clock và exit code ở [tóm tắt máy đọc](../evidence/stage_c_nav2_runtime_20261207_01/summary.json). Gate và wait timeout được giữ nguyên sau thử nghiệm.

## Sửa kiểm tra trước arm

- Dùng client ROS GetState trên observer/executor hiện có, truy vấn từng dịch vụ bằng phản hồi typed thay cho tiến trình ros2 CLI riêng. Chỉ chấp nhận mã PRIMARY_STATE_ACTIVE, giữ deadline và ghi service timing theo CLOCK_MONOTONIC. Thay đổi này đi qua lỗi CLI AMCL ở ba phiên sau.
- Dùng API Gazebo Transport topic_info để lấy số publisher, subscriber và kiểu thông điệp cho cả /model/robot_aplus/cmd_vel và /model/robot_aplus/guarded_cmd_vel. Vẫn yêu cầu đúng một publisher Twist mỗi topic và kiểm tra owner ROS/bridge như trước. Phiên mới nhất ghi một publisher và một subscriber cho cả hai topic. Binding không cung cấp PID/GID qua các trường dùng ở đây. Snapshot không thay thế bằng chứng định danh supervisor ở ROS. [Endpoint thực tế](../evidence/stage_c_nav2_runtime_20261207_01/llvmpipe_two_zero/gazebo_command_endpoints.json).

## LiDAR dưới tải

Trong run 2 luồng, khoảng giữa cùng hai mẫu mô phỏng 7,05 và 7,10 s là **500,174 ms tại Gazebo** và **475,167 ms tại ROS**. Khi runner FAIL, tuổi mẫu ROS là **344,570 ms**, vượt 300 ms. Có callback clock chỉ 1,165 ms trước lỗi. Điều này cho thấy clock vẫn chạy quanh mốc lỗi và khoảng trống scan đã xuất hiện ngay trên đường quan sát native Gazebo. Không quy phần lớn khoảng trống cho bridge ROS.

Việc đặt LP_NUM_THREADS=2 giảm số luồng Gazebo quan sát được từ tối đa 41 trong run cấu hình mặc định có ghi PID xuống 21 trong run thử. CPU PSI some avg10 gần lỗi lần 2 luồng là 33,19%. Lần mặc định so sánh dừng sớm ở lifecycle và có CPU PSI 15,38% gần lỗi, nên hai tải không tương đương. Chưa chứng minh renderer, WSL hoặc CPU là nguyên nhân duy nhất. Thử 2 luồng không qua gate và không được chọn làm cấu hình pilot. [Mesa LLVMpipe](https://docs.mesa3d.org/envvars.html?highlight=variables), [số liệu tài nguyên](../evidence/stage_c_nav2_runtime_20261207_01/llvmpipe_two_zero.resources.jsonl).

## Heartbeat và abort

Run 2 luồng ghi invalid_heartbeat_clock_domain. Kiểm tra source tìm thấy monitor lấy monotonic time trước khi đọc heartbeat. Khi tiến trình sản xuất thay file nguyên tử giữa hai thao tác, tuổi tính ra có thể âm. Đã đổi thứ tự lấy giờ sau khi đọc và thêm test mô phỏng một bản heartbeat mới xuất hiện trong khi đọc. Log cũ không lưu giá trị heartbeat tương ứng, nên chưa quy chắc lần báo lỗi đó cho race đã tìm được. Cùng run, từ lúc guard quyết định abort tới khi Gazebo CLI trả thành công là 1,675 s. Robot đứng yên cả run, nên không có phép đo latency dừng cơ học mới. [Abort trace](../evidence/stage_c_nav2_runtime_20261207_01/llvmpipe_two_zero/independent_abort_events.jsonl).

Không dùng Python Gazebo request qua thread làm đường arm mới. Probe không có service cho thấy một khoảng khoảng 706 ms giữa hai lượt chạy của thread theo dõi trong khi request đang chờ, vượt lease 250 ms. Probe không đủ để xác định hết phần thời gian giữ GIL, nhưng chưa chứng minh phương án bảo toàn cadence heartbeat.

Sửa heartbeat cuối được kiểm thử offline. Gazebo sau bản sửa heartbeat cuối, pilot bằng goal, PPO/SAC và benchmark là **NOT RUN**. Cần một profile runtime giữ đủ scan/TF đồng bộ và abort theo giới hạn hiện hành trong phiên 15 s trước bước điều hướng. Ngưỡng watchdog 300 ms, E-stop 0,85 s và heartbeat lease 250 ms được giữ nguyên.

[Regression](../evidence/stage_c_nav2_runtime_20261207_01/pytest_final.log) · [Git status](../evidence/stage_c_nav2_runtime_20261207_01/git_status.txt).
