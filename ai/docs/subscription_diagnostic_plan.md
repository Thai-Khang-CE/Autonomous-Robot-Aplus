# Chẩn đoán subscription và supervisor decision trong Stage B1b

Trạng thái: phương án đã trao đổi với ChatGPT qua Chrome; implementation và integration mới NOT RUN. Đây là review kỹ thuật, không phải bằng chứng runtime PASS hay phê duyệt mở motion. B1b policy gate vẫn BLOCKED; Stage C chưa có scope chính thức.

## Phạm vi tối thiểu

1. Fixture riêng từng subscription, không phát command khác zero. Ghi topic/type, object identity, PID/TID, boot ID, monotonic clock trước bước take; ghi exception và re-raise nguyên trạng. Không sửa ROS installation. Nếu dùng executor adapter cho diagnostic thì kiểm tra tương thích với phiên bản rclpy hiện có; không đưa nó vào production chỉ để đổi kết quả.
2. GID từ graph chỉ mô tả endpoint được quan sát; không mặc định đó là source của message gây lỗi. Khi thiếu message info hoặc match duy nhất, ghi UNOBSERVED/AMBIGUOUS.
3. Trace candidate callback và supervisor tick: local sequence, candidate created/received time, epoch, arm state, TF, sensor source/receipt times, downstream status, exact reason và output. Snapshot lấy từ chính feedback/decision đã được production logic sử dụng; không gọi snapshot lần hai để tái tạo trạng thái. Local sequence không đổi Twist semantics và không giả là ID xuyên bridge.
4. Writer không chặn đường điều khiển; ghi counters, drop/error, lifecycle completion và clock/boot provenance. Trace thiếu hoặc overhead không chấp nhận được giữ gate BLOCKED.
5. Offline fault injection phải chứng minh đúng subscription được định danh, exception vẫn lan ra, cleanup giữ fail-closed, stale/previous-epoch state không được arm. Bắt được exception dự kiến là diagnostic capture PASS, không phải runtime stability PASS.
6. Chỉ sau offline checks đạt mới cân nhắc một isolated zero-only integration: owner hợp lệ, clock/current epoch và downstream fresh, explicit arm, mọi final command/wheel targets zero, correlated stop, clean shutdown. Dừng ngay ở mandatory failure; không retry tự động.

## Điều kiện quyết định

- Diagnostic capture PASS: trace đầy đủ, dropped=0, đúng topic/type và state thực dùng, exception propagation còn nguyên.
- Integration PASS: một arm, toàn zero, không watchdog fault trong cửa sổ yêu cầu, correlated stop và shutdown hợp lệ.
- Có thể đồng thời DIAGNOSTIC CAPTURE PASS và INTEGRATION FAIL; không gộp hai kết quả.
- Không đủ timestamp/source identity hoặc callback-state: BLOCKED/UNOBSERVED.
- Giữ watchdog 300 ms và emergency-stop criterion 0.85 s. Không SAC/PPO motion, training, sửa main, push/merge, Overleaf hoặc checkpoint.

## Bằng chứng nền

Xem sac_motion_qualification.md và ai/evidence/b1b_motion_gate_2026-12-06/sac_08s_run1/offline_sac_evidence_audit.json. Audit cũ không thể được bổ sung hồi tố bằng snapshot mới. Historical failures giữ nguyên UNRESOLVED.
