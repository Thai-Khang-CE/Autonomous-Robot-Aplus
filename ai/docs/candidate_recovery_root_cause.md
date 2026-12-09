# Candidate recovery và worker shutdown

## Hai lỗi đã xác minh

1. Supervisor _stop cập nhật _requires_new_command_after ở mọi tick MISSING_COMMAND/STALE_COMMAND. Khi inference/delivery kết thúc sau tick chờ, một command còn TTL 300 ms và tạo sau arm/fault vẫn bị loại vì boundary tiếp tục chạy phía trước. Hai test offline tái hiện FAIL trước sửa, PASS sau sửa. Sửa giữ boundary tại arm/fault; nếu đang có output chuyển động mà mất command thì vẫn cập nhật boundary một lần. Test bổ sung bảo đảm command trước sự cố không thể kích hoạt lại. Đây là lỗi logic được xác nhận, chưa phải causal proof cho từng candidate trong raw SAC cũ.

2. Worker không xử lý SIGINT của harness, dẫn đến KeyboardInterrupt và returncode 1 khi teardown. Run disarmed_sac_diagnostic_01 chứng minh lỗi; sau sửa disarmed_sac_final_01 worker returncode 0, process group rỗng. Chỉ KeyboardInterrupt có chủ đích được xử lý; RuntimeError vẫn propagation, cleanup lỗi vẫn báo và destroy node vẫn chạy.

## Verification

- 188 pytest PASS (33.83 s); hai ROS packages build hoàn tất (44.3 s).
- Fixture ROS riêng: 50 message mỗi loại PoseStamped, LaserScan, Odometry, Clock, String, TFMessage; không lỗi take.
- zero_final_01: preflight PASS trên source cuối; xem verification_summary.json cho child cleanup và zero-command counts.
- disarmed_sac_final_01: tám candidate zero, không arm, worker cleanup exit 0; đây là readiness/shutdown check, không chứng minh policy movement.
- Diagnostic adapter chỉ ở evidence fixture, không sửa ROS installation. Fault injection chứng minh exception topic được ghi và re-raise. Phiên đầu zero_diagnostic_01 có SyntaxError ở adapter; preflight exit 0 không được coi là instrumentation PASS. Failed adapter và log được giữ.
- Lần regression ban đầu thiếu PYTHONPATH/gz bị collection error; log được giữ, rerun với overlays đúng đạt 188 PASS.

## Blocker còn lại

RuntimeError lịch sử tại rclpy._take_subscription không tái hiện trong các run mới. Không gán nó cho SIGINT, NumPy ABI hay bug boundary khi thiếu evidence. Cảnh báo NumPy/OpenCV vẫn tồn tại. Historical watchdog 304.510 ms và publish 318.592 ms vẫn UNRESOLVED. Policy motion gate chưa được mở; không chạy moving SAC/PPO trong lượt này. Stage C thiếu scope chính thức.

Evidence: ai/evidence/supervisor_candidate_recovery/ (before_fix, after_fix, recovery_boundary_review, regression_final, build, fixtures, diagnostic logs và raw isolated runs). Không commit/push/merge/main/Overleaf/checkpoint edits.


## Review trong session ChatGPT mới

Đã bàn giao và review tại conversation 6b14d93e-ed90-83ec-9f12-88838ee6d790. Review đề nghị kiểm chứng command lặp, out-of-order, TTL và disarmed trước runtime. Đã thêm hai test: duplicate được giữ chỉ trong TTL gốc, out-of-order bị loại và không đẩy boundary vô hạn, command mới sau boundary được forward; disarmed luôn zero. Regression mới: 190 passed, 1 warning in 35.79s, exit 0 (
egression_review.log). Source production không thay đổi thêm sau build hai package.

Fixture ROS với LaserScan chứa Inf/NaN nhận đủ 50 messages mỗi loại, không tái hiện exception (subscription_nonfinite.log). Không suy ra Inf/NaN an toàn cho observation; các safety validator vẫn giữ nguyên. Kết quả chỉ loại bỏ khẳng định vô căn cứ rằng mọi message Inf/NaN đều gây lỗi take trên môi trường này.

Lỗi take lịch sử chưa được tái hiện; không thể hồi tố xác định topic từ raw traceback cũ. Các PASS trên không thay thế yêu cầu kiểm chứng lỗi runtime và không mở policy motion gate.


## Decision tracing và shutdown fixture bổ sung

Ba isolated ROS fixture nhận 999/1000/1000 LaserScan rồi SIGINT đều exit 0 và cleanup sạch. Không tái hiện RuntimeError, không chứng minh SIGINT là root cause. Raw lifecycle có PID/TID, boot ID, monotonic timestamp trong subscription_shutdown_01..03.log.

Đã thêm supervisor_decision trace từ feedback và decision thực dùng trong tick, không lấy snapshot lần hai. Regression source mới: 190 passed in 36.63s. zero_decision_trace_01 preflight exit 0, trace hoàn chỉnh dropped=0 và final commands zero; kết quả chi tiết trong decision_trace_verification.json. Đây là PASS instrumentation/runtime zero-only, không phải PASS giải quyết historical subscription error.


## Chẩn đoán RuntimeError khi SIGINT tới trong lúc nhận TF

Raw take-22100.jsonl và lifecycle của disarmed_trace_01 ghép được cùng PID/TID 22100, boot ID ea28c212-0d30-44cc-b9fd-3ed571f00fdf, và CLOCK_MONOTONIC. Worker bắt đầu take_message trên /tf (tf2_msgs/TFMessage) ở 64584142668516 ns. Harness gửi SIGINT tới process group ở 64584142741462 ns, tức 72,946 microsecond sau khi take bắt đầu. Native take ném RuntimeError: Unable to convert call argument '0' to Python object ở 64584143354988 ns, 613,526 microsecond sau SIGINT. Worker trả mã 1 khi cleanup.

Đây là bằng chứng mạnh cho lỗi shutdown có thể tái hiện: SIGINT tới đúng lúc rclpy executor đang nhận TF, sau đó phát sinh lỗi trong take_message. Không có kernel signal trace hoặc native stack để chứng minh signal trực tiếp làm hỏng pybind conversion; vì vậy kết luận được giới hạn ở race giữa xử lý tín hiệu/shutdown và subscription take. Bằng chứng này không giải thích lịch sử watchdog 304,510 ms hoặc publish 318,592 ms.

## Cooperative shutdown và kiểm chứng mới

ros_shutdown.py dùng handler SIGINT/SIGTERM chỉ đặt Event, gọi rclpy.init(..., SignalHandlerOptions.NO), rồi để spin_once hoàn tất thao tác đang chạy trước khi thoát loop. Worker và supervisor cùng dùng đường này. RuntimeError bất ngờ vẫn được truyền ra ngoài. Ba lượt disarmed policy-readiness disarmed_cooperative_02/03/04 mỗi lượt nhận 8 candidate zero, không arm, worker cleanup exit 0 và không sinh trace ngoại lệ mới.

zero_cooperative_01, zero_postfix_02 và zero_postfix_03 đạt strict zero-only preflight: arm explicit, quan sát zero ít nhất 1 s, final Twist đều zero, correlated stop được nhận, lease refresh gap lớn nhất lần lượt 112,233 / 134,343 / 131,915 ms, không watchdog expiry, trace summary đầy đủ và Gazebo thoát sạch. zero_postfix_04 pass các assertion preflight và giữ zero, nhưng ros2 launch không dừng sau SIGINT/SIGTERM; wrapper buộc SIGKILL sau grace 7 s, launcher return -9 và thiếu watchdog.jsonl.summary.json. Lượt 4 không được tính là qualification PASS; các lượt còn lại dừng do lifecycle/evidence không đầy đủ.

Regression hiện tại: 192 pytest PASS (exit 0; cảnh báo ABI NumPy/OpenCV và Matplotlib/Axes3D), hai ROS package build PASS, py_compile và git diff --check PASS. Raw evidence mới ở ai/evidence/supervisor_candidate_recovery/zero_cooperative_01/, disarmed_cooperative_02/ đến 04/, và zero_postfix_02/ đến 04/. Run 4 không xác định nguyên nhân Gazebo shutdown stall; subsystem bị kẹt chưa quan sát được. Gate 1 cho policy motion vẫn BLOCKED, không chạy SAC/PPO.
