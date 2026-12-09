# Isolated publish native diagnosis

Ngày 2026-12-06. B1b vẫn BLOCKED; không mở lại Gazebo qualification sau run_08 FAIL. Tất cả thử nghiệm dưới đây dùng topic /diagnostic/zero_cmd, ROS_DOMAIN_ID=213 và Twist zero; không có Gazebo simulator/controller hoặc robot.

## Kết quả

- ROS publisher depth 1 reliable + receiver depth 10, timer 20 Hz và callback status 100 Hz: 3571 publish trong 30 s, max measured interval 0.576060 ms, receiver 3568. Không trigger stack.
- Thêm Gazebo Transport callback clock ~1 kHz, partition riêng: 3570 publish, max 0.432754 ms, 29754 clock callback, receiver 3569. Không trigger stack.
- Đây là hai điều kiện cô lập, không tương đương full supervisor/bridge/simulator. Chênh lệch count có observation-window/lifecycle khác nhau; không suy ra mất message. Không có bằng chứng loại trừ FastDDS, Gazebo callback hay scheduling trong hệ thống đầy đủ.

Observer dùng mmap để quan sát publication đang chạy mà không chờ logger flush, đọc /proc syscall/wchan và cấp quyền ptrace đúng một helper PID/start ticks/boot ID. Không đổi Yama. Sampling 5 ms, trigger >50 ms. Record interval trong fixture bao gồm việc ghi state vào mmap trước publish, không được coi là phép đo middleware thuần như production direct timestamps.

## Validation bộ bắt stack

capture_smoke cố ý chèn usleep 200 ms sau publish thứ 100 (fixture diagnostic, không sửa production). Trigger sau 50.631 ms, eu-stack exit0; TID sender có clock_nanosleep -> __nanosleep -> usleep -> ffi_call. Cả sender/receiver exit0. Đây là PASS cơ chế capture; KHÔNG phải tái hiện lỗi middleware. Ptrace tạm dừng thread, vì vậy latency sau lúc capture bị ảnh hưởng và không dùng làm acceptance stopping time.

Evidence: ai/evidence/isolated_publish_native/comparison.json; run_01/; run_gz_clock_01/; capture_smoke/trigger.json, native_stack.txt, verification.json. fixture*.py, observe*.py và run*.sh giữ nguyên để tái lập.

## Bước tiếp theo

Dùng cơ chế capture đã kiểm chứng trên actual supervisor trong diagnostic disarmed fixture; tuyệt đối không arm nếu watchdog fault. Native stack của sự kiện production 294.369 ms hiện vẫn UNOBSERVED. Không đổi QoS, executor hoặc safety limits theo giả thuyết. Historical 304.510 ms vẫn UNRESOLVED.

Production source không đổi ở lượt này. Hồi quy production gần nhất là 208 pytest PASS và hai ROS package build PASS từ trace_queue_contention; không ghi chúng thành kết quả chạy lại ở lượt này. Các script diagnostic mới được py_compile và git diff --check riêng.


## Actual supervisor và phiên đầy đủ không arm

actual_supervisor_01 (fixture tổng hợp, không simulator/controller): 3565 zero publish; max interval 9.962123 ms, thread CPU 9.307399 ms; không trigger native capture, hai process exit0. Đây không phải acceptance cho cấu hình đầy đủ.

actual_disarmed_native/run_01 dùng actual supervisor + ROS/Gazebo bridge/world, không gọi arm: 438 publish_return zero, max direct interval 11.134566 ms, không watchdog expiry, observer/child exit0. Wrapper diagnostic ghi trạng thái call vào mmap và reject mọi nonzero command. Native capture không trigger vì không có call pending >50 ms. Không tái hiện lỗi.

Tuy nhiên supervisor summary ghi dropped=2, completed=true. TRACE COMPLETENESS FAIL; không tính run này là strict PASS hoặc qualification. Bản sửa queue chọn drop khi mutex bận có thể giảm completeness; nguyên nhân từng drop (full hay mutex busy) chưa được ghi riêng, không suy đoán chính xác từ tổng 2. Cần sửa/kiểm chứng producer queue để vừa không chờ mutex writer vừa giữ được record ở tải nominal; không nới tiêu chí dropped=0. Không chạy thêm Gazebo sau phát hiện này.

Evidence: ai/evidence/actual_disarmed_native/run_01/diagnostic_result.json, supervisor.jsonl.summary.json, proc_observer_summary.json, bridge binary, watchdog traces và diagnostic/sitecustomize.py. Các file historical được giữ. Native stack của stall thực vẫn UNOBSERVED, B1b BLOCKED. Production source không đổi trong lượt; chỉ thêm scripts/evidence. Không dùng pass của fixture làm bằng chứng root cause được giải quyết.
