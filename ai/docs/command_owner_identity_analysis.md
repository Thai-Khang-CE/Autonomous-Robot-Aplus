# Xác minh danh tính publisher /cmd_vel

## Kết quả quan sát trực tiếp

Fixture ROS/DDS tái hiện _NODE_NAME_UNKNOWN_ trên cùng một GID 010ffb46b50171040000000000001303. GID xuất hiện ở monotonic 9928,594280879 s, tên command_safety_supervisor xuất hiện ở 9928,667720886 s. Trong khoảng 73,440 ms này graph có endpoint nhưng chưa có metadata node hoàn chỉnh. Fixture không phát Twist. Python child PID 437, start_ticks 992823, Linux boot ea28c212-0d30-44cc-b9fd-3ed571f00fdf. Các snapshot thô gồm topic, type, GID, node/namespace và QoS.

Publisher native GID được đọc qua C API rcl_publisher_get_rmw_handle và rmw_get_gid_for_publisher ngay trong process tạo publisher. Với rmw_fastrtps_cpp, GID native 24 byte có 16 byte định danh và 8 byte padding zero, graph cung cấp 16 byte. Helper kiểm tra implementation chứa fastrtps và padding zero, từ chối các representation khác. GID native và graph khớp. Đây là evidence endpoint cụ thể thuộc child được tạo trong fixture, không suy ra từ publisher count đơn thuần. Phiên bản này chỉ được xác minh với RMW Fast RTPS đang cài.

Historical snapshot scheduling_diagnosis/strict có một endpoint tên unknown khi supervisor PID 850 còn sống. Fixture mới chứng minh metadata trễ là một cơ chế gây unknown có thể tái hiện. Trace historical không có native publisher identity nên không khẳng định chắc chắn historical endpoint đó thuộc supervisor.

## Sửa gate fail-closed

Gate cũ chụp metadata một lần sau khi observer thấy command zero. Gate mới chờ tối đa 3 s cho identity đầy đủ, nhưng không chấp nhận unknown để arm. Ngay khi tạo publisher, supervisor có thể ghi identity evidence vào file mới do harness chỉ định qua ROBOT_APLUS_OWNER_IDENTITY. File chứa native GID, PID, /proc start_ticks và boot ID. Đây là diagnostic identity record cục bộ cùng user, không phải cơ chế chống process độc hại.

Harness yêu cầu child còn sống, /proc start_ticks/boot/PID không đổi, identity file mới và khớp process record. Endpoint duy nhất phải có cùng GID, node command_safety_supervisor, namespace / và geometry_msgs/msg/Twist. Metadata known phải ổn định ít nhất 100 ms. Publisher thứ hai, GID khác hoặc node known khác gây reject ngay. Unknown/thiếu metadata giữ gate đóng đến timeout. Recheck được gọi ngay trước explicit arm. Bản sửa không gửi thêm candidate command và không retry arm.

Đã thêm command_owner_identity.py, optional identity record trong ros_command_supervisor.py và gate trong verify_policy_navigation.py. Tests kiểm tra unknown, rogue name, sai GID/type/namespace, count khác 1, process record cũ và PID đã mất. Fixture native/graph PASS. Không có đổi QoS.

## Giới hạn tích hợp

Một lượt strict đã thử sau sửa, nhưng supervisor lỗi trước tạo publisher do marker ftrace diagnostic không truy cập được từ user thường. Lượt FAIL này giữ nguyên trong ai/evidence/owner_identity/strict. Gate mới chưa được thực thi đến trạng thái accepted trong Gazebo. Sau lỗi đã dừng, không retry. Marker trực tiếp trong constructor supervisor được gỡ ở bản code cuối. Chưa có preflight tích hợp trên bản cuối sau gỡ marker, vì chỉ một lượt đã được thử.

Unknown metadata root mechanism đã được xác minh trong fixture. Điều kiện cho phép đề xuất qualification 10 lượt chưa đạt vì preflight tích hợp và downstream readiness chưa được xác minh. Gate 1 BLOCKED.

## Tái xác minh tích hợp owner gate

Chu kỳ owner_gate_integration hiện tại PASS. Supervisor thật khởi tạo được dưới user nvviet05, AP_OWNER_MARKER không được constructor sử dụng. Fixture duplicate/unknown/stale/dead-process reject PASS. Một strict zero-only exit 0, endpoint native GID khớp graph, owner metadata ổn định 598,707 ms, explicit arm accepted ở epoch 0 với status nguồn tuổi khoảng 7,383 ms. Max lease age 145,170 ms, không expiry, mọi command/target zero. 157 pytest và hai ROS build, syntax/diff checks PASS. Đây là lần xác minh hiện tại sau khi marker được gỡ. Historical integration PermissionError vẫn FAIL trong evidence cũ. Xem owner_gate_integration_verification.md và ai/evidence/owner_gate_integration. Sẵn sàng review qualification 10 lượt riêng, chưa mở motion. Historical latency vẫn UNRESOLVED.
