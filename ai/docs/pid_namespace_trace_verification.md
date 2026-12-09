# PID/TID namespace và ftrace

## Cập nhật hiện hành — actual supervisor mapping PASS

Private ftrace marker xác nhận local PID/TID34325 → trace TID672; boot/start_ticks khớp actual supervisor,94481 scheduling events,0 overrun. User thường được kiểm tra marker access trước simulator; không có privileged marker trong constructor production. Capture xong đã gỡ đúng private instance/bind.1351 final commands zero,0 arm,0 expiry; native waits và runqueue được phân biệt trong run khỏe, chưa tái hiện315ms. Historical mappings chỉ có giá trị theo lifecycle riêng. [Phép đo, raw evidence và giới hạn](runtime_prearm_stall_analysis.md). Các đoạn dưới giữ lịch sử những lần chưa map được actual supervisor.


Kernel tracing dùng PID namespace tổ tiên, trong khi /proc của Ubuntu WSL hiển thị PID namespace distro. NStgid/NSpid trong /proc chỉ có các giá trị nhìn được từ proc mount hiện tại, không đưa ra kernel TID trực tiếp. Không suy ra kernel TID bằng cộng một offset.

## Controlled mapping đã PASS

Root private ftrace instance ghi trace_clock mono. Worker thực hiện trace_marker trong chính thread, nội dung có local_pid=679, local_tid=769. Kernel trace header ghi TID 18577. Script chụp /proc/679/task/769/status và stat ngay khi thread còn sống. NStgid=679, NSpid=769, namespace pid:[4026532398], start_ticks=1003890. Header và marker cùng một event xác nhận local thread 769 tương ứng kernel thread 18577.

Sau marker, filter sched_switch dùng prev_pid/next_pid 18577, sched_wakeup dùng pid 18577. Raw mapping.trace có wakeup và switch-in của đúng 18577, khác với local 769. Controlled worker ngủ 3 s rồi kết thúc, capture của status cho thấy còn sống khi mapping được ghi. Mapping chỉ có giá trị cho lifecycle đó; không tái dùng TID ở run khác.

Instance, event filters và buffers riêng được tắt và xóa sau capture. Global tracing không được chỉnh. mapping_stats.txt lưu per-CPU counters. Script map_capture.py và mappings.json giữ marker, status, stat và namespace.

## Supervisor và bridge mapping còn BLOCKED

Lượt strict thử truyền trace_marker path cho supervisor và diagnostic bridge. File đã chmod 0666 nhưng các parent tracefs directory chưa cho user thường traverse, nên supervisor raise PermissionError trước tạo publisher. Đây là lỗi của phép đo diagnostic trong lượt này. Bridge mở marker không thành công nên không có mapping bridge. Không có kernel TID đáng tin cho hai process mục tiêu. Bộ lọc controlled worker được xác minh riêng; không dùng nó để quy scheduling của supervisor.

Sau failure, đã gỡ marker khỏi constructor supervisor. Không chạy lại strict. Các file mapping chỉ chứng minh kỹ thuật ánh xạ bằng event tự phát từ controlled thread, chưa đáp ứng mapping supervisor/bridge end-to-end. Không suy luận middleware, GIL hoặc scheduling delay từ trace này. Historical latency vẫn UNRESOLVED.
