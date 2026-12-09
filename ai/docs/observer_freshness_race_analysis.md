# Race trong phép đo freshness của observer — 2026-12-08

Đã tái hiện có kiểm soát lỗi snapshot trong `ReadinessObserver.freshness_failures()`: code lấy monotonic `now` trước, sau đó đọc timestamp callback có thể vừa được cập nhật. Khi callback chạy giữa hai thao tác, timestamp mới có thể lớn hơn `now`; điều kiện `0 <= age <= 0,300` gán lỗi stale cho dữ liệu thực ra rất mới. Đây là một cơ chế xác nhận bằng test, không phải kết luận suy từ CPU thấp.

## Bằng chứng

- `baseline_1ms20hz` FAIL zero-only tại wall 41712,741817; clock receipt cuối 41712,740717 và watchdog receipt cuối 41712,740793, đều khoảng 1 ms trước failure. Lỗi báo clock/watchdog stale nhưng không có khoảng trống 300 ms tương ứng trong CSV. Phiên này không có lệnh nonzero, không policy.
- Test `test_callback_update_after_now_cannot_make_recent_data_falsely_stale` chủ động cập nhật callback giữa lúc lấy `now` và kiểm tra. Code cũ FAIL đúng nhãn giả; 4 test khác PASS (`snapshot_red.log`).
- Code mới copy các trường callback và copy dictionary TF trước khi lấy `now`; kiểm tra age với thời gian kết thúc snapshot. Không nới future tolerance, stale limit hoặc epoch validation. Test sau sửa **5/5 PASS**, gồm stale thật, timestamp tương lai và epoch cũ vẫn bị từ chối (`snapshot_green.log`).
- `snapshot_fixed_1ms20hz` PASS một cửa sổ zero-only **120 giây wall**, không arm lại tự động, không thay ngưỡng. Log native WorldStatistics/resource collector có 0 bản ghi drop.

Không gọi snapshot này atomic trên toàn bộ ROS state: mỗi trường được copy một lần, TF copy riêng; đây là sửa thứ tự lấy thời gian, tránh đọc receipt tương lai do concurrent callback. Epoch/sensor synchronization vẫn kiểm tra như trước. Runtime failure lưu snapshot age đã dùng để ra quyết định, giúp tránh suy đoán từ giá trị đã thay đổi sau đó.

## Giới hạn

Không áp lỗi observer này cho `sacfull_03`: scan ROS thật sự có gap 348 ms, native observer có gap 319 ms. Lượt đó tiếp tục FAIL và phải xác minh simulator/sensor riêng. Không giải thích hay sửa lại nhãn watchdog 304,510 ms hoặc publish 318,592 ms lịch sử.

Evidence: `ai/evidence/sustained_sensor_health_20261208/`, gồm source-before, red/green exit code, zero-only FAIL/PASS, native health/resource traces. Thay đổi chỉ ở fixture và test; supervisor/watchdog/control path không đổi.
