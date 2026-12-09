# Phân tích tĩnh lifecycle Gazebo sau zero-only run

## Phạm vi và kết luận

Đây là đối chiếu source với một trace đã thu, không chạy lại simulator. Run strict zero-only `postfix_shutdown_qualification_guarded/run_01` **FAIL** vì Gazebo server không kết thúc theo shutdown path hiện có; harness gửi SIGKILL sau khi hết grace 7 s. Nguyên nhân bên trong server/plugin chưa xác định. Gate 1 vẫn **BLOCKED**.

## Timeline có xác nhận

Dữ liệu đầy đủ trong `ai/evidence/postfix_shutdown_qualification_guarded/run_01/launch.log.lifecycle.jsonl`:

1. Process wrapper là GNU `timeout -k 6s -s INT 90s ros2 launch ...`, PID/PGID 665; ROS launch CLI PID 666; boot ID `ea28c212-0d30-44cc-b9fd-3ed571f00fdf`.
2. Harness ghi `stop_requested`, rồi gửi SIGINT bằng pidfd tới owner CLI PID 666 (`scope=launch_owner`).
3. `launch.log` ghi ROS launch phát SIGINT cho `parameter_bridge`, `robot_state_publisher` và `gz-1`. Các ROS child được ghi clean exit.
4. Sau 5 s, ROS launch báo gz-1 chưa terminate và escalation sang SIGTERM.
5. Đến grace 7 s của harness, process-group snapshot còn timeout PID 665, launch PID 666, Gazebo PID 718 (`S`). Harness gửi SIGKILL; wrapper return `-9`, group rỗng.

Journal ghi signal issuance và process state, không ghi một signal-ack từ Gazebo. Vì vậy không khẳng định SIGINT/SIGTERM đã được xử lý bởi server.

## Đường finalization theo source

Trong `src/robot_aplus_simulation/src/command_watchdog.cpp`, `~CommandWatchdog()` gọi `StopTrace()` rồi mới log event `destroy`. `StopTrace()` đánh dấu worker dừng, notify, join writer thread, ghi summary JSON, rồi log `watchdog_trace_summary`. Run không có summary file, không có summary stderr và không có destroy event. Logger `watchdog.log.lifecycle.jsonl` thuộc tiến trình `gz topic -e`, không đại diện cho destructor plugin.

## Giới hạn suy luận

Quan sát hiện tại không phân biệt được các trường hợp:

- Gazebo không đi tới unload/destructor plugin;
- destructor bắt đầu nhưng writer `join()` hoặc file I/O chưa hoàn tất;
- một bước khác trong Gazebo teardown chặn trước đó.

PID ở trạng thái `S` tại một snapshot không chứng minh deadlock, lock contention hoặc wait cụ thể. Không có thread backtrace/futex trace cho PID 718 trong run này. Do đó đây là **UNRESOLVED**; mọi cơ chế cụ thể chỉ là giả thuyết được source hỗ trợ.

## Quyết định

- PASS: shutdown cleanup của supervisor integration run này; 1937 trace records, dropped=0, supervisor exit 0.
- PASS: zero-only command facts trong trace: 472 publish call/return, 114 watchdog receive/refresh, max command age 124.050 ms, correlated stop ack, không ghi watchdog expiry.
- FAIL: strict integration lifecycle; Gazebo bị SIGKILL, plugin final summary thiếu.
- NOT RUN: qualification run_02–run_10, mọi chuyển động PPO/SAC.
- BLOCKED: Gate 1. Không sửa watchdog/grace hoặc production Gazebo code khi chưa có nguyên nhân được chứng minh.

## Tham chiếu API chính thức

Tài liệu Gazebo Sim API 8.15 mô tả `gz::sim::Server::Stop()` là thao tác dừng các simulation đang chạy: [Server Class Reference](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1Server.html#_details). Đây là API server-side, không chứng minh đường CLI SIGINT của run này đã gọi hoặc hoàn tất `Stop()`; journal chỉ có log từ ROS Launch về forwarding và process còn sống. Tham chiếu này không làm thay đổi phân loại root cause **UNRESOLVED**.


## Bổ sung: diagnostic lifecycle zero-only — 2026-12-06

Một lượt actual zero-only chạy trên plugin đã xác minh bằng /proc/<pid>/maps và SHA-256 520ce83d922809871fd310513f133635a03364d169e6e356660a1e38a5254fcb. Boot ID ea28c212-0d30-44cc-b9fd-3ed571f00fdf, Gazebo PID 31369, writer TID 31459.

Marker sequence 1–14 hoàn chỉnh. Destructor entry tại 71565817369397 ns; trace_stop_enter 71565817415475; stop requested 71565817453725; writer stop observed 71565817508444; writer loop exit 71565817524739; join end 71565817721960; summary begin/end 71565817732292 / 71565817984161; trace_stop_return 71565818031305; marker cuối plugin_destructor_body_pre_close 71565818050252. StopTrace tổng 0.616 ms, join 0.263 ms, ghi summary 0.252 ms. Không marker error.

Harness gửi một SIGINT tới launch CLI PID 31317. Grace 7 s giữ nguyên; launch exit 0 trong 209.226 ms, process group rỗng, không escalation hoặc forced kill. Watchdog summary sequence 254/dropped 0/writer joined; supervisor summary 2259/dropped 0/completed.

Lượt này không tái hiện stall. Nó không giải thích hoặc sửa historical zero_postfix_04; nguyên nhân vẫn UNRESOLVED. Qualification không chạy, Gate 1 BLOCKED. Chi tiết nằm trong shutdown_runtime_verification.md và evidence diagnostic_summary.json.

## Stack native của lần treo đã tái hiện

Nguồn là `ai/evidence/prearm_clock_eligible_odometry/run_02/native.log`, `watchdog_lifecycle_markers.jsonl` và `launch.log.lifecycle.jsonl`. Gazebo PID 34643 còn sống sau 3 s kể từ SIGINT. Trên TID chính, signal handler chạy trong lúc PublishStats đang ở NodeShared::CheckSubscriberInfo. Handler vào SensorsPrivate::Stop rồi chờ std::thread::join. TID render 34727 ở pthread_mutex_lock trong quá trình hủy GpuLidarSensor. TID writer 34730 vẫn chờ condition variable, marker cuối là diagnostic_ready. Hết hạn 7 s, harness gửi SIGKILL, launcher trả -9. Không có chứng cứ định danh chủ mutex. Hai sự kiện thời gian lịch sử 304,510 ms và 318,592 ms chưa có lời giải thích nhân quả.

Bản sửa giới hạn ở teardown của preflight sau correlated stop và xác minh endpoint. Hệ thống gọi dịch vụ Gazebo /server_control với stop=true trong partition riêng, kiểm tra acknowledgement và pidfd của đúng Gazebo đã nạp plugin, sau đó gửi SIGINT cho launch owner. Hạn 7 s bao gồm cả hai bước. Nếu cooperative stop thất bại, harness tiếp tục thu dọn theo đường độc lập và báo lỗi. Zero-only world fixture đã xác minh service và exit thực tế. Xem `ai/evidence/prearm_clock_eligible_odometry/server_stop_fixture/result.json`. Kết quả qualification được lưu riêng trong `ai/evidence/prearm_cooperative_server_stop/outcomes.json`.
