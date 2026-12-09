# Xác minh cleanup supervisor sau SIGINT

## Kết luận

Một lỗi check-then-use trong shutdown đã được tái hiện bằng trace production. Bản sửa nhỏ có **offline regression PASS**, nhưng chưa chạy ROS/Gazebo sau sửa. Qualification attempt chứa lỗi được giữ là **FAIL**; không relabel. Gate 1 và 10-run qualification vẫn **BLOCKED**.

## Bằng chứng trước sửa

Raw run: `ai/evidence/prearm_shutdown_owner_qualification/run_01/`.

- `supervisor.log`: `KeyboardInterrupt` tại `rclpy.spin` / executor waitset.
- Trong `finally`, `rclpy.ok()` trả nhánh cho phép final `_publish(Velocity())`; `_publish` gọi `count_publishers`, rồi `RCLError: rcl node's context is invalid`.
- `supervisor.log.lifecycle.jsonl`: supervisor PID 680 nhận SIGINT qua process group, exit 1, group empty.
- `validation_error.log`: thiếu `supervisor.jsonl.summary.json`, nên Python trace tail completeness không xác minh được.
- `watchdog.jsonl.summary.json`: 230 events, dropped 0, writer joined. Watchdog max receive age 109.191 ms; không có expiration event trong captured trace.
- `explicit_arm.json`, `preflight_stop_event.json`: arm accepted epoch 0; stop `preflight-459` được nhận và ack trước teardown.
- `supervisor.jsonl`: 474 call/return pairs; tất cả records đều zero. Summary thiếu nên completeness của tail không đảm bảo.

Đây là cleanup/evidence failure sau stop ack. Không được xem là in-arm watchdog expiry. Không giải thích historical 304.510 ms / 318.592 ms.

## Sửa code

Trong `ai/src/robot_aplus_rl/ros_command_supervisor.py::main`:

1. Bắt riêng `KeyboardInterrupt` từ spin.
2. Xóa candidate và cập nhật trạng thái emergency-stop thuần local.
3. Không gọi publish/query ROS graph sau SIGINT, vì context có thể bị đóng bất đồng bộ giữa kiểm tra và sử dụng.
4. Dùng các `finally` lồng nhau để thử đóng inputs, destroy node, ghi shutdown event, đóng trace writer và `rclpy.try_shutdown` kể cả khi một bước cleanup lỗi.
5. Không nuốt unexpected executor/ROS exceptions; nhánh không phải SIGINT chỉ publish zero best-effort khi context vẫn báo hợp lệ.

Controlled stop vẫn phải có correlated downstream ack trước teardown; process-loss fallback và watchdog 300 ms giữ nguyên. Bản sửa không chứng minh physical stop.

## Kiểm thử sau sửa

`ai/tests/test_supervisor_shutdown.py`: 7 offline fault-injection cases PASS (SIGINT không publish sau context race; unexpected executor error propagate; cleanup vẫn chạy khi publish/input/trace close lỗi; constructor failure; context closed; writer close error propagate).

Current regression artifacts: `ai/evidence/prearm_shutdown_owner_qualification/run_01_review/current_regression/`.

- pytest: 175 PASS, 1 warning.
- `robot_aplus_description` + `robot_aplus_simulation` colcon build: PASS.
- py_compile: PASS.
- `git diff --check`: PASS.
- Exact command script: `current_regression/run.sh`.

Các kiểm thử này chạy sau source fix nhưng không gồm ROS/Gazebo integration.

## Quyết định

- PASS: offline regression xác nhận teardown cleanup paths đã được kiểm thử.
- FAIL: frozen qualification `run_01`, Python summary thiếu/supervisor exit 1.
- BLOCKED: Gate 1, vì chưa có một ROS/Gazebo integration sau sửa và chưa có 10/10 zero-only qualification.
- NOT RUN: run_02–run_10, reset/re-arm trên code sửa, moving-stop, PPO/SAC.

Không tạo commit. Giữ toàn bộ historical PASS/FAIL; watchdog 300 ms và emergency stop 0.85 s không đổi.

## Kiểm chứng tích hợp sau sửa: run FAIL do Gazebo shutdown

Sau khi review offline, tạo qualification attempt mới với manifest `8cd1c595220a646d93d438a1efbfdcf30e6a79f22a5b1fc9eb6726a406a84ae1`, không sửa tiêu chí và không nhập attempt vào run lịch sử. Một invocation cấu hình đầu dùng `GZ_PARTITION` prefix sai, bị guard từ chối trước ROS/Gazebo (`ai/evidence/postfix_shutdown_qualification/run_01`); được giữ nguyên. Attempt corrected-prefix riêng nằm ở `ai/evidence/postfix_shutdown_qualification_guarded`.

Run corrected-prefix `run_01` thực sự arm zero-only và kết thúc correlated stop, nhưng validator **FAIL** do lifecycle evidence không đạt. Supervisor sửa cleanup path được tích hợp thực tế trong run này:

- Explicit arm accepted ở epoch 0; status nguồn hiện thời.
- 472 `cmd_vel_publish_call` và 472 `cmd_vel_publish_return`, tất cả zero.
- Supervisor summary ghi 1937 records, `completed=true`, `dropped=0`, PID 863, boot ID khớp.
- Supervisor nhận SIGINT, thoát 0; process group rỗng. Như vậy đường cleanup của supervisor vượt qua integration này.
- Watchdog ghi 114 receive và 114 lease refresh; max command age 124.050 ms < 300 ms; không thấy expiration trong trace. Stop `preflight-644` downstream received và acknowledged.
- **Toàn run vẫn FAIL:** strict validator yêu cầu launch log chứa boot/drop completion, nhưng watchdog plugin summary không được ghi. Launch CLI nhận SIGINT đúng owner, các ROS child thoát sạch; Gazebo server không kết thúc trong 5 s, launch escalated SIGTERM, rồi harness timeout 7 s buộc SIGKILL toàn group. `launch.log.lifecycle.jsonl` kết thúc `returncode=-9`; tiêu chí no forced teardown/clean Gazebo exit bị vi phạm.

Trace cho thấy Gazebo shutdown stall là nguyên nhân trực tiếp của FAIL/lifecycle evidence thiếu: plugin không hoàn tất Stop summary trước khi server bị kill. Vì sao Gazebo server không thoát sau SIGINT/SIGTERM vẫn **UNRESOLVED**. Đây là blocker riêng với cleanup race của supervisor đã được xác minh; không quy lỗi launcher này cho bản sửa supervisor.

Attempt dừng ngay: run_02–run_10 **NOT RUN**. Không retry, không tăng grace period, không thay watchdog hoặc validator. Không có nonzero final command hoặc motion. Historical watchdog 304.510 ms và publish 318.592 ms vẫn **UNRESOLVED**.

## Phân tích tĩnh lifecycle Gazebo (không chạy lại)

Đối chiếu source `command_watchdog.cpp` với journal run_01:

- Destructor của plugin gọi `StopTrace()` trước, sau đó mới ghi `watchdog_lifecycle event=destroy`.
- `StopTrace()` đặt cờ `trace_stopping_`, notify worker, `join()` worker, ghi `*.summary.json`, rồi mới ghi `watchdog_trace_summary` ra stderr.
- Trong run, launch journal cho thấy ở mốc stop còn Gazebo PID 718 và các process launch/timeout; tới wait timeout 7 s chỉ còn PID 665, 666, 718; PID 718 ở trạng thái `S`. SIGKILL được gửi vào group và launch wrapper kết thúc `-9`.
- Không có `watchdog_lifecycle event=destroy`, `watchdog_trace_summary` hay `watchdog.jsonl.summary.json` trong run. `watchdog.log.lifecycle.jsonl` là process `gz topic -e` quan sát status (PID 668), không phải plugin process.

Điều này xác nhận server/plugin finalization chưa được quan sát hoàn tất. Chỉ từ bằng chứng này không thể phân biệt plugin destructor chưa được gọi với destructor đã vào `StopTrace()` nhưng đang chờ worker `join()`/I/O. `wait_timeout` ghi process state `S` tại một snapshot, không phải kernel stack hoặc xác nhận futex/lock đang chặn. Vì vậy nguyên nhân Gazebo shutdown hang vẫn **UNRESOLVED**; deadlock hoặc writer-thread hang chỉ là giả thuyết source-supported, không phải kết luận.

Không có bản sửa production được áp dụng cho Gazebo/watchdog: chưa có evidence đủ để chọn nguyên nhân cụ thể, và nới grace hoặc đổi plugin shutdown path có thể che lỗi thay vì xác minh nó.
