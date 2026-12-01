# A03–A04 — Kiểm chứng giới hạn lệnh và watchdog ngoại tuyến

`OfflinePolicyAdapter.tick` tạo quyết định thuần dữ liệu với lý do, vận tốc đầu ra, vận tốc giải mã từ model và target đã clamp khi hợp lệ. Module không phụ thuộc ROS. Lượt đầu trả zero để arming. Các tick tiếp theo kiểm tra clocks, độ tươi và độ lệch giữa scan/pose, frame, quan sát, vùng trống và action.

## Quy tắc và bằng chứng

| Quy tắc | Kết quả test ngoại tuyến |
|---|---|
| Action 2D `v=(a0+1)/2×0,35`, `ω=a1×1,5` sau clip [−1,1]. | PASS. Test giá trị biên, ngoài biên và action shape hoặc dtype không hợp lệ. Cùng hàm giải mã với môi trường số. Policy gốc chỉ tiến. |
| Saturation theo giới hạn Gazebo, v ≤0,25 m/s, ω trong ±0,7 rad/s. | PASS. Test đối chiếu giá trị mặc định với DiffDrive Xacro và quan sát target. Chọn saturation sau giải mã thay vì đổi thang action đã huấn luyện. |
| Slew rate tối đa 0,12 m/s² và 0,6 rad/s². | PASS. Test ramp lên, giảm tốc, đảo góc và clock sim chạy nhanh hơn clock monotonic. Δt bị chặn ở giá trị nhỏ nhất giữa delta sim, delta monotonic và 0,2 s. |
| Giới hạn tuổi sample 0,3 s theo cả sim stamp và monotonic receipt, lệch scan/pose tối đa 0,15 s. | PASS. Test stale, timestamp tương lai, timestamp đi lùi, NaN và lệch timestamp. |
| Clock thiếu hoặc không hợp lệ, pause hoặc tick bị trễ trên 0,3 s, rewind. | PASS. Clock rewind giữ zero tới khi tạo adapter mới và caller cung cấp dữ liệu của episode mới. Watchdog cần được gọi theo lịch độc lập với ROS sim time trong giai đoạn live. |
| Mất input, frame/scan lỗi, action NaN/Inf/shape lỗi, exception của policy, goal đã đạt hoặc clearance thấp. | PASS. Trả ngay (0,0) và reset ramp. Sau fault có thể phục hồi trên tick mới hợp lệ, ngoại trừ rewind. Hard stop bỏ qua giới hạn slew của phần mềm. |
| Vật cản giữa hai hướng policy. | PASS. Guard xét min toàn scan, bao gồm beam không được policy dùng. Khoảng cách guard ngoại tuyến dùng max(0,25 m, radius cấu hình) cộng `v×max_sample_age + v²/(2×a_max)` từ lệnh linear trước đó. |

Giới hạn động cơ mặc định khớp Xacro. Các ngưỡng thời gian và khoảng trống là giá trị dự kiến để test offline. Khoảng guard dựa trên lệnh trước, thiếu vận tốc đo, footprint thật, góc quay và độ trễ servo. Không dùng số này làm bảo đảm phanh. Khi trả zero, DiffDrive vẫn có động lực học và cơ chế ramp riêng. Test không xác nhận dừng vật lý.

Synchronous inference có thể block caller. Live integration cần watchdog wall-time độc lập có deadline và quyền dừng được kiểm chứng ngay cả khi callback policy treo, ROS clock pause hoặc mất bridge. Chưa triển khai publisher/MUX và chưa chứng minh hệ thống chỉ có một nguồn lệnh. [Kết quả replay](policy_runtime_verification.md) · [Giới hạn Stage A](integration_readiness_report.md)
