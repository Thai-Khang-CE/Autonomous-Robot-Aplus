# Kiểm tra gián đoạn Windows/WSL và độ tin cậy của trace cũ

Trước thay đổi, nhánh feat/gazebo-policy-adapter ở HEAD ac19312596b63a0e2b01876a0278751267a72133; mọi tệp chưa commit của B57–B62 vẫn tồn tại. Không reset/clean working tree. Đã lưu bản sao diff có binary và tar của các tệp untracked ở /home/nvviet05/robot_aplus_ws/watchdog_lifecycle_evidence/; SHA-256 ghi trong ai/evidence/watchdog_lifecycle/preexisting_backup_hashes.txt. Bản gốc trong repo vẫn giữ nguyên.

## Dòng thời gian

| Sự kiện | Thời gian |
|---|---|
| Windows User32 event 1074: yêu cầu power off | 2026-12-01 17:39:36 +07 |
| EventLog 6006: dừng | 2026-12-01 17:40:08 +07 |
| Windows boot tiếp theo | 2026-12-01 20:42:25 +07 |
| WSL boot của phiên ghi trace | khoảng 2026-12-02 07:39 +07 |
| Trace reset all cũ, file events/topology/launch | 2026-12-02 09:35:40 +07 |
| Trace reset time_only cũ | 2026-12-02 09:36:39 +07 |

Nguồn: windows_power_events.json (System event IDs, record IDs, múi giờ), interruption_timeline.json (WSL boot ID, stat file, PID và timestamp monotonic). Event 1074 cho biết Windows ghi một yêu cầu tắt máy; bản ghi không chứng minh nguyên nhân pin. Mốc Windows restart và WSL boot đều **trước** các trace reset cũ, nên gián đoạn nguồn điện không thể trực tiếp làm mất publisher trong các trace đó.

Trace reset all cũ có một lần launch, Gazebo PID 11895, không có sự kiện launch_first_exited trước trace_end. World clock vẫn có một publisher ở cuối trace. Watchdog publisher cuối cùng được ghi tại monotonic 6968.006 s, yêu cầu reset tại 6968.041 s, và mẫu topology đầu thấy publisher mất tại 6971.046 s. Khoảng cách 3,0 s phản ánh lịch lấy mẫu/độ trễ request của trace cũ; không dùng nó làm thời gian plugin thực bị hủy. Các trace mới lấy trực tiếp sự kiện vòng đời plugin trong cùng PID và cùng miền monotonic.

Một Gazebo PID 4816 còn chạy trong WSL hiện tại thuộc GZ_PARTITION=robot_aplus_qualification_clock_reset_cli, khác với các partition cô lập mới. Dụng cụ thử kiểm tra không có publisher world clock trước mỗi launch. Không dừng hoặc sửa tiến trình cũ này.

Kết luận: dữ liệu cũ không bị gián đoạn máy làm sai lệch kết luận mất publisher. Hạn chế: trace cũ không lấy PID start-ticks từng mẫu; trace mới đã bổ sung và xác nhận một PID xuyên suốt.
