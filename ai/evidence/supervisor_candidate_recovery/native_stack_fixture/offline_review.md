# Đối chiếu snapshot trước SIGKILL
Nguồn gốc là zero_postfix_04/launch.log.lifecycle.jsonl, event wait_timeout. PID Gazebo 27165, start_ticks 6743344. Có 42 TID, gồm 38 futex_do_wait, hai epoll, một poll và một unix_stream_read_generic. TID chính 27165 gọi syscall 202 với op 0x80 và expected value 2. Snapshot thiếu chuỗi frame native và danh tính chủ khóa. Launch ghi nhận hai bridge và robot_state_publisher đã thoát, Gazebo còn sống sau SIGTERM. Không thể định danh hàm C++ gây treo qua dữ liệu này.

Ubuntu elfutils 0.190 được giải nén riêng. Fixture biên dịch bằng gcc -O0 -g. eu-stack chạy từ tiến trình cha cho thấy clock_nanosleep → __nanosleep → sleep → fixture_wait → main. Cùng user khi chạy từ tiến trình ngang hàng bị EPERM, ptrace_scope=1. Log nằm bên cạnh báo cáo.

Một diagnostic zero-only độc lập dùng domain 207 và partition robot_aplus_qualification_native_shutdown_01. Bộ thu dự kiến lấy native stack nếu Gazebo đúng identity còn sống sau 3 giây teardown. Launch thực tế thoát 0 sau 202,872 ms từ đầu grace, nhóm trống. Vì thế nhánh attach Gazebo chưa được kiểm chứng. Stop preflight-32602 có downstream receipt và ack. Không tính lượt này vào qualification. Lỗi cũ và Gate 1 vẫn mở cho điều tra.

Kết quả zero_shutdown_probe. Có 70 dòng vận tốc cuối đều bằng zero, 126 lần nhận và 126 lần gia hạn watchdog, tuổi lệnh lớn nhất 138,099 ms. Supervisor và watchdog đều hoàn tất trace, dropped=0.

Kiểm tra sampler trên Gazebo riêng, world rỗng, không có robot. Invocation đầu thiếu PATH của Gazebo và dừng trước khi tạo server (FileNotFoundError: gz). Sau khi source /opt/ros/jazzy/setup.bash, ancestor eu-stack thoát 0, ghi được native frame của PID 33001. Tại thời điểm lấy mẫu lúc server đang chạy, TID chính ở pthread_cond_wait qua Node::TopicInfo và SimulationRunner::Run. Đây là mẫu đối chứng của server đang hoạt động. SIGINT sau khi thu stack, pidfd báo process đã thoát trong 7 s. Xem empty_world_sourced/native.log, result.json và inspect_empty_world.py.
