# B81–B86: phân tích RuntimeError khi rclpy đọc subscription

## Bảo toàn và môi trường

Nhánh `feat/gazebo-policy-adapter`, HEAD đầu lượt `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`; toàn bộ thay đổi chưa commit và bằng chứng B75 được giữ nguyên. Bản sao trước khi sửa đặt ngoài repo tại `/home/nvviet05/robot_aplus_ws/subscription_recovery_evidence/preexisting_tracked.patch` (SHA-256 `808ad3c4d71019498a8a349c5e77a26db31928b9f61104f49358640162ab79aa`) và `preexisting_untracked.tar` (SHA-256 `e34258f36fbc2e855249e94f018d3e753bb2553e668cd516daa30fb26a548923`).

Ubuntu 24.04.5 WSL2, ROS 2 Jazzy, Python 3.12.3, `rmw_fastrtps_cpp`. Supervisor gọi `rclpy.spin(node)`, sử dụng `SingleThreadedExecutor` mặc định và một context từ `rclpy.init()`; `TransformListener(..., spin_thread=False)`. Trong cùng tiến trình còn callback Gazebo clock qua `gz.transport13` và thread chỉ đọc stdout của topology monitor. Không tìm thấy executor ROS thứ hai hoặc thao tác destroy subscription trong lúc spin. Các lần chạy dùng ROS_DOMAIN_ID/GZ_PARTITION riêng; một Gazebo cũ PID 4816 tồn tại ở partition khác, không có endpoint trùng trong các phiên kiểm tra.

## Traceback gốc và giới hạn nhận diện

B75 `policy_preflight_updated/supervisor.log` ghi RuntimeError ở `rclpy.executors._take_subscription` → `sub.handle.take_message(sub.msg_type, sub.raw)`: `Unable to convert call argument '0' to Python object`. Log gốc không chứa `sub.topic_name`, nên **không thể xác nhận subscription cụ thể**. Khi đó supervisor thoát trước arm; watchdog `expired` sau 300,678 ms và wheel target vẫn zero.

Thăm dò `diagnostic_sitecustomize.py` ghi tất cả subscription được tạo và ghi topic nếu `_take_subscription` ném RuntimeError, rồi ném lại nguyên trạng. Năm lần tái hiện zero-only với thăm dò **không tái hiện cùng RuntimeError**: chúng dừng ở phép kiểm sẵn sàng e-stop của Gazebo; phiên 4/5 ghi `transport_ok=false`. `diagnostic_reproduction_4` ghi supervisor exit `-11` (SIGSEGV) và faulthandler stack chưa đủ để gán một subscription; `diagnostic_reproduction_5` ghi 499.800 byte before/after take trace, nhưng không có take lỗi. Không sửa ROS được cài, không catch rồi bỏ qua RuntimeError. Không quy SIGSEGV hoặc lỗi e-stop cho một topic khi chưa có chứng cứ.

Các subscription ứng viên của supervisor (theo source và trace tạo subscription):

| Topic | Message | QoS / callback | Node/executor |
|---|---|---|---|
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | profile của `TransformListener`; callback TF | `command_safety_supervisor`, SingleThreadedExecutor |
| `/scan` | `sensor_msgs/LaserScan` | sensor data: best effort, volatile, depth 5; `_on_scan` | cùng node/executor |
| `/odom` | `nav_msgs/Odometry` | sensor data; `_on_odom` | cùng node/executor |
| `/clock` | `rosgraph_msgs/Clock` | sensor data; `_on_clock` | cùng node/executor |
| `/model/robot_aplus/command_watchdog/status` | `std_msgs/String` | reliable, volatile, depth 10; `_on_downstream_status` và `_on_downstream` (hai subscription) | cùng node/executor |
| `/goal_pose` | `geometry_msgs/PoseStamped` | reliable, volatile, depth 1; `_on_goal` | cùng node/executor |
| `/cmd_vel_policy` | `geometry_msgs/TwistStamped` | reliable, volatile, depth 1; `_on_candidate` | cùng node/executor |
| `/policy_safety/stop_request` | `std_msgs/String` | reliable, volatile, depth 10; `_on_stop_request` | cùng node/executor |

Không có bằng chứng bridge restart trong phiên lỗi gốc hoặc loạt nominal. Việc rclpy shutdown do SIGINT ở vài trace chẩn đoán tạo `RCLError: publisher's context is invalid` trong đường cleanup; nó xảy ra **sau** preflight FAIL, không giải thích được RuntimeError trước arm. Không suy diễn đây là cùng lỗi.

## Lỗi harness được tách riêng

Harness B75 đã thêm callback Gazebo `/world/aplus/clock` trong cùng Python process/GazeboNode dùng synchronous e-stop service. Năm phiên chẩn đoán kiểu đó đều dừng ở phép kiểm service; `abort_probe.json` ghi `transport_ok=false` (phiên 4/5). Đây là tương quan mạnh với callback dày 1 kHz, chưa phải chứng minh stack-level. Sửa tối thiểu cho harness: `record_gazebo_clock.py` ghi clock trong tiến trình chỉ đọc riêng; harness vẫn kiểm một publisher Gazebo/ROS, clock freshness và epoch, và supervisor vẫn dùng kiểm clock trực tiếp của nó. Sau tách process, service phản hồi trong preview và các preflight kế tiếp. Không đổi logic supervisor, watchdog, middleware, ngưỡng 300 ms hoặc 0,85 s.

**Rủi ro chưa giải quyết:** một preflight trong mỗi loạt 10 vẫn có watchdog `expired` trước stop (300,986 ms và 304,510 ms). Ở lượt đầu, supervisor log có tick gaps 333–369 ms; lượt kiểm nghiêm ngặt thứ hai không có log gap >150 ms, nên chưa phân biệt được mất publish ROS, bridge trễ hay đường nhận Gazebo. Watchdog fail closed và pose vẫn zero. Chưa có đủ trace ROS publication độc lập và downstream receipt từng zero để xác định chặng lỗi. Không tuyên bố RuntimeError gốc đã được sửa tận gốc.
