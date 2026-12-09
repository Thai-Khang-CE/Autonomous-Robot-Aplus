# Khắc phục đường gửi Fast DDS của supervisor trong Gazebo

## Bằng chứng tái hiện

Phiên `armed_replay_01_lean` dùng cùng world, watchdog cùng SHA-256 với run 06, giao thức arm zero-only 1 giây và cấu hình Fast DDS mặc định. Ở publish số 1, trước lúc arm, observer bắt stack của PID/TID 67729. `publish()` kéo dài 306,304 ms theo outer trace. Trong đó, probe đo một lần chờ mutex 302,478 ms tại `libfastrtps.so.2.14` và địa chỉ trả về `0x2ce588`. Syscall của đúng TID ghi `FUTEX_WAIT_PRIVATE` với cùng địa chỉ mutex. Lệnh cuối chỉ zero. Watchdog chưa hết lease trong phiên này vì sự kiện xảy ra ở startup, trước cửa sổ arm và trước khi có lease cần được duy trì. Native capture có thể làm thay đổi timing, vì vậy đây là bằng chứng định vị lỗi, không dùng thời lượng này để chấm an toàn.

Disassembly đối chiếu thấy `0x2ce583` là lời gọi `pthread_mutex_lock` và `0x2ce588` là nơi trả về. Trong [mã Fast DDS 2.14.7](https://github.com/eProsima/Fast-DDS/blob/v2.14.7/src/cpp/rtps/participant/RTPSParticipantImpl.h#L267-L307), đường `RTPSWriter::send_nts()` gọi `sendSync()` và lấy `m_send_resources_mutex_` của participant trước khi gửi. Một thread khác trong stack đang ở `SharedMemTransport::find_port()` dưới `StatefulWriter::matched_reader_add()`. Đây là bằng chứng SHM discovery và chờ khóa gửi chồng thời gian. Trace này chưa đọc trường owner của mutex để gán chính xác TID giữ khóa, chưa tái hiện expiration 304,510 ms và không quy sự cố cũ cho phần cứng.

## Sửa cấu hình có phạm vi nhỏ

[rmw_fastrtps Jazzy](https://github.com/ros2/rmw_fastrtps/blob/jazzy/rmw_fastrtps_shared_cpp/src/participant.cpp#L170-L192) tắt builtin transports trong chế độ `LOCALHOST`, sau đó tự thêm SHM và UDP. Vì vậy chỉ đặt `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` không loại được SHM. Phiên đầu dừng trước arm khi phát hiện mapping `fastrtps_port*` còn hoạt động.

Luồng kiểm định chuyển động Gazebo dùng profile XML riêng cho supervisor với Fast DDS custom UDPv4, giao diện và discovery peers tại `127.0.0.1`, builtin transports tắt. Supervisor dùng cấu hình discovery từ profile. Probe, bridge và worker giữ chế độ discovery của fixture. Mỗi preflight kiểm tra process thực dùng đúng profile, có socket DDS thuộc loopback và không có mapping SHM Fast DDS, rồi mới cho arm. Hai socket wildcard 10317 và 10318 được xác minh riêng bằng Gazebo Transport với tiến trình không nạp ROS. Các mapping trace `shm-event-notifier` khác mapping dữ liệu Fast DDS. Một lần kiểm tra ban đầu đã dừng trước arm vì phân loại nhầm chúng, và được giữ nguyên. Profile và mã harness nằm trong fingerprint để chứng nhận preflight cũ không được dùng cho cấu hình mới.

Không đổi command owner, action scaling, QoS ROS, watchdog 300 ms hay ngưỡng stop 0,85 s. Các hiệp định an toàn và giới hạn motion giữ nguyên phạm vi.

## Đối chứng cấu hình

`loopback_armed_replay_02_legacy-sampler` chạy arm zero-only với bộ lấy mẫu tài nguyên của run 06. Có 437 lần publish khớp trace, tất cả zero, 122 refresh, tuổi lệnh khi receive lớn nhất 134,201 ms. Publish dài nhất 26,431 ms. Probe thấy một khóa 3,224 ms thuộc Python, không có khóa dài thuộc Fast DDS. Không expiry và không timeout. Hai cấu hình còn có khác biệt do native capture và tải lấy mẫu, nên không dùng tỷ số giữa hai đại lượng dài nhất làm dự đoán hiệu năng.

Bằng chứng ở `../evidence/native_publish_wait_probe/`: `armed_replay_01_lean/proc_wait_capture.json`, `analysis_armed_replay_01.json`, `analysis_loopback_armed_02.json`, `ros_profile_isolation.json`, `gazebo_isolation.json`, và log các lần cấu hình không qua gate.

## Sửa teardown và kết quả qualification

Chuỗi đầu `loopback_qualification_01` dừng ở run 02. Supervisor đã arm, lệnh cuối đều zero, stop được Gazebo xác nhận và không có watchdog expiration. Sau khi harness gọi `/server_control`, tiến trình Gazebo PID 69715 chết với SIGSEGV trong `libgz-sim8.so.8` và không ghi summary của watchdog. Wrapper ROS trả 0 vì đã thu dọn xong các tiến trình phụ. Validator vẫn trả 1, giữ run 02 là **FAIL**, run 03–10 là **NOT RUN** của chuỗi đó.

Trong [Gazebo Sim 8.15.0](https://github.com/gazebosim/gz-sim/blob/gz-sim8_8.15.0/src/ServerPrivate.cc#L387-L402), `/server_control` đặt yêu cầu stop vào một thread riêng. Lỗi vừa thấy xảy ra trong cửa sổ gọi đường này, trước destructor plugin. Chưa có mapping đầy đủ của tiến trình tại thời điểm crash để gán vị trí gọi cụ thể trong binary. Bản sửa giới hạn ở fixture: plugin `FixtureShutdown` chỉ nhận yêu cầu đóng phiên. Callback Transport đánh dấu yêu cầu, mô phỏng phát sự kiện stop trong `PreUpdate` trên thread của vòng update. Harness gọi dịch vụ này sau khi stop an toàn đã được watchdog xác nhận và trạng thái zero đã được kiểm tra. Đây là bước đóng simulator. Đường emergency stop và watchdog vẫn hoạt động độc lập.

**PASS Gate 1 cho cấu hình UDP loopback và teardown fixture mới.** Chuỗi `loopback_qualification_02` đạt 10/10 phiên độc lập. Cả mười phiên xác minh một chủ publisher, dữ liệu và clock đúng epoch, arm tường minh, lệnh đều zero, stop có tương quan và Gazebo thoát sạch với đủ trace. Tổng cộng 4.598 publish zero và 641 lần observer nhận zero từ ROS. Tuổi lệnh lớn nhất khi watchdog nhận là 147,974 ms, dưới ngưỡng 300 ms. Publish lâu nhất là 9,664 ms. Thời gian dài nhất từ yêu cầu đóng fixture tới xác nhận process đã thoát là 602,233 ms. Số liệu cuối là thời gian teardown, không phải phép đo dừng robot.

Bằng chứng chấm đủ mười phiên nằm ở `../evidence/native_publish_wait_probe/loopback_qualification_02/qualification_summary.json` và `outcomes.jsonl`. Căn nguyên chính xác của lần hết lease lịch sử 304,510 ms vẫn UNRESOLVED. Chuỗi lần này xác nhận bản thay thế đường gửi có vấn đề đạt tiêu chí preflight trên cấu hình vừa kiểm định. Motion trên cấu hình mới, ngưỡng dừng từ chuyển động 0,85 s và Stage C là **NOT RUN** ở lượt này.

Hồi quy cuối, cùng cấu hình: 210 pytest PASS, build hai package ROS PASS, py_compile PASS và git diff --check PASS. Các lệnh và exit code nằm ở `regression_udp_teardown/`.

Git: `feat/gazebo-policy-adapter` tại `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158` với 14 file tracked sửa và 84 mục untracked, chưa stage. Xem `qualification_final_git_status.json`.


## Cập nhật chuyển động trên cấu hình loopback

[Chuỗi kiểm định B1b mới](loopback_motion_acceptance.md) đã đạt preflight, moving-stop, SAC và PPO ngắn trên cấu hình loopback. SAC và PPO tiến về đích nhưng chưa tới đích.
