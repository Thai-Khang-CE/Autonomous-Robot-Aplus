# Định vị thời gian chờ khóa trong ROS publish

**Gate 1 vẫn BLOCKED.** Bộ đo đã thấy các lời gọi mutex thực bên trong `publish()` của supervisor và xác định đúng nơi gọi khi tạo chờ có chủ đích. Hai phiên Gazebo zero-only không tái hiện lỗi lịch sử. Gốc của lần hết lease 304,510 ms và gốc native của lần chờ futex trong run 06 vẫn **UNRESOLVED**.

## Bộ đo

- `LD_PRELOAD` chỉ áp dụng cho tiến trình supervisor trong harness chẩn đoán. Một scope đi theo từng publish của `/cmd_vel`. Guard hiện có kiểm tra cả sáu thành phần Twist đều zero và cho observer bên ngoài thấy publish đang diễn ra qua mmap.
- Hàm bọc `pthread_mutex_lock` gọi nguyên hàm glibc, đếm các lời gọi trong scope và lưu tối đa 16 lần chờ từ 2 ms trở lên trong bộ nhớ của thread. Sau khi publish trả về mới tìm địa chỉ thuộc thư viện/hàm nào và đưa record vào hàng đợi trace có sẵn.
- Các record nối bằng sequence của host trong cùng supervisor và có PID, TID, boot ID và `CLOCK_MONOTONIC`. Command trace, probe và Gazebo xác nhận cùng boot. Không dùng Twist zero để ghép định danh qua middleware.
- Đo được thời gian và nơi gọi của những mutex đi qua biểu tượng được bọc khi lời gọi trả về. Probe này không thấy futex bên trong các API khác, khóa nội bộ bỏ qua wrapper, thread giữ khóa hoặc publish bị treo vĩnh viễn. Observer sẵn có tiếp tục dò native stack ở ngưỡng 50 ms. Bản thử preload chỉ dùng để chẩn đoán. Thời gian giữa outer trace và native scope bao gồm mã bọc và ghi trace. Đây không phải phép đo riêng ảnh hưởng của probe lên middleware.

## Kết quả

| Phép thử | Trạng thái | Số liệu |
| --- | --- | --- |
| Mutex thử bị giữ khoảng 80 ms | PASS | Probe ghi 80,133 ms, đúng `take_fixture_lock` trong `libtest_wait_fixture.so`. Cùng mutex khi không bị giữ không tạo bản ghi chờ ≥2 ms. |
| Gazebo disarmed 35,005 s | PASS | 1.151 publish zero khớp scope và 30.352 lời gọi mutex được bọc. 824 refresh, tuổi lệnh lớn nhất lúc receive 126,007 ms. Publish lớn nhất 11,863 ms. |
| Gazebo disarmed với 8 chu kỳ tạo/hủy subscriber DDS | PASS | Tất cả chu kỳ nhận được zero, tổng cộng 105 Twist. 1.122 publish zero khớp scope và 29.840 lời gọi mutex được bọc. 799 refresh, tuổi lệnh lớn nhất lúc receive 145,096 ms. Publish lớn nhất 9,078 ms. |
| Tái hiện khoảng kẹt trong `publish()` | NOT REPRODUCED | Không có chờ ≥2 ms ở các lời gọi mutex quan sát được, không watchdog expiration, không kích hoạt bắt stack và không có arm transition ở cả hai phiên. |
| Bản sửa production, qualification sau sửa, motion | NOT RUN | Chưa có bằng chứng đủ để sửa mutex, middleware hay QoS trong production. |

Phiên DDS chỉ thay đổi vòng đời của một subscriber chẩn đoán trong domain biệt lập, giữ nguyên supervisor, watchdog, bridge và quyền publish. 8 lần tạo/hủy subscriber có bắt tay và nhận dữ liệu thật. Không tái hiện stall với tải này chỉ giới hạn giả thuyết discovery ở tình huống đã thử. Không loại trừ các dạng contention khác hay phân bổ CPU của host.

Hai phiên đã dừng bằng stop event tương quan. Ngưỡng 300 ms và 0,85 s được giữ theo hợp đồng. Các lần hết lease lịch sử vẫn giữ kết quả FAIL. Một lần kẹt tự nhiên với cùng biểu hiện, cùng scope và stack hoặc vị trí futex là chứng cứ còn thiếu trước khi xác nhận sửa căn nguyên.

## Bằng chứng

`../evidence/native_publish_wait_probe/` giữ probe C/Python, smoke, hai runner, trace và kết quả tổng hợp `analysis_fixture_01.json`, `analysis_discovery_01.json`, `discovery_cycles.json`. Binary probe được build cục bộ với `gcc -Wall -Wextra -Werror -O2 -g -fPIC -shared -Wl,-z,defs` và nằm trong mẫu Git ignore cho `.so`.

`regression/` giữ lần đầu exit pytest 3 do chạy bằng Python của venv thiếu `lark` cho plugin ROS `launch_testing`; build hai package, py_compile và diff check exit 0. Runner đối chiếu dùng Python hệ thống có ROS dependencies và chèn site-packages của venv cho pytest/SB3, giữ log ở `regression_02/`.

Hồi quy bằng runner đối chiếu: 210 pytest PASS. Hai package ROS build PASS. py_compile và git diff --check PASS. Các cảnh báo ABI NumPy của extension ROS và Axes3D vẫn xuất hiện trong log; suite trả exit 0.

Git HEAD `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158` ở nhánh `feat/gazebo-policy-adapter`. Có 12 tệp tracked đã sửa và 81 mục untracked ở chế độ normal, không staged diff. Chi tiết ở `git_status_and_diff.json`.


## Kết quả sau khắc phục Fast DDS và teardown

Phiên tiếp theo đã bắt được 302,478 ms chờ mutex của Fast DDS tại RTPSWriter::send_nts(). Cấu hình loopback UDPv4 và teardown mới đã đạt 10/10 preflight zero-only. Xem [bản sửa và bằng chứng](fastdds_loopback_remediation.md).
