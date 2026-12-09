# Chẩn đoán scheduling tập trung trước pre-arm

## Kết quả và quyết định

Gate 1 BLOCKED. Đã thực hiện đúng một lượt strict zero-only. Lượt dừng tại kiểm tra owner ROS trước arm. Snapshot ghi một endpoint /cmd_vel với node _NODE_NAME_UNKNOWN_, nên không xác nhận được owner command_safety_supervisor. Không retry và không thay logic ownership. Reset/re-arm end-to-end NOT RUN sau failure này. Historical 304,510 ms và khoảng publish 318,592 ms vẫn UNRESOLVED.

Không có correction runtime trong lượt này. Các thay đổi mới chỉ là script thu và phân tích dữ liệu. Không đủ bằng chứng để đề xuất qualification 10 lượt.

## Instrumentation boundaries và execution context

Supervisor gọi rclpy.spin, SingleThreadedExecutor mặc định, default callback group mutually exclusive. Timer dùng steady clock 50 ms. _publish tạo Twist, tăng sequence, đọc graph publisher count và tạo fields trước cmd_vel_publish_call. trace_event đọc thread CPU và monotonic rồi enqueue vào queue. Sau đó mới gọi rclpy publisher.publish, rồi trace_event cho return. Elapsed call-to-return bao gồm phần enqueue/logging còn lại sau timestamp của call, publish handle, Python/native binding và scheduling trong khoảng. Không coi toàn bộ interval là CPU thực thi trong RMW.

ROS Jazzy publisher.py dùng with self.handle rồi gọi native __publisher.publish(msg). Chưa có lock acquisition, native stack hoặc GIL ownership trace. Bridge dùng rclcpp::spin, callback được quan sát trên main thread trong dữ liệu hiện có. ROS conversion và Gazebo Publish được bọc bằng mốc riêng, binary row năm uint64. Thread CPU đo trong từng thread, CLOCK_MONOTONIC so sánh trong cùng Linux boot. Các lần đọc CPU/wall không atomic, có sai lệch ở mẫu ngắn.

Historical startup_readiness/strict_1 có supervisor publish sequence 5 elapsed 318,591906 ms. Bridge callback entry interval 365,654517 ms. Callback liền sau chỉ thực thi 0,111339 ms. CPU time và native wait source của failure cũ chưa được đo. Có overlap thời gian, không có message ID để ghép chính xác sequence với callback.

## Scheduler tracing được thử và giới hạn đã chứng minh

Kernel WSL 6.18.58.1 có sched_switch, sched_wakeup, sched_wakeup_new. Root tạo private ftrace instance, trace_clock mono và buffer riêng, không thay global tracing configuration. Bộ ghi chỉ bật các event với filter PID/TID động của supervisor và parameter_bridge trong partition robot_aplus_qualification_latency_strict. Raw trace, các lần cập nhật filter và per-CPU counters được giữ. Instance đã tắt event, dừng tracing và xóa sau thu.

Dữ liệu scheduler chỉ có 27 dòng, không chứa thread supervisor 850. Các dòng containerd xuất hiện do bộ lọc trùng số PID ở namespace khác. namespace_probe.py xác nhận cùng một process có PID local 519, còn trace_marker ghi kernel PID 14527. PID namespace distro là pid:[4026532398]. Vì vậy filter local PID không xác nhận được scheduler của các process mục tiêu. Zero overrun trong file stats không làm dữ liệu này đủ để quy nguyên nhân.

Đây là lỗi observability trong script chẩn đoán được ghi nhận trong lượt này. Chưa có mapping kernel TID cho các process đã kết thúc. Không có dữ liệu để phân chia elapsed của failure cũ thành runnable queue wait, sleep/blocking, futex hay GIL. Theo giới hạn một focused cycle và failure đầu, không chạy lại mô phỏng để thu mapping mới.

Sampler /proc ở strict/resources.jsonl ghi trạng thái thread, schedstat, wchan, PSI, resource cùng boot. Tần suất 100 ms giới hạn việc phát hiện wait ngắn. Nó không thay thế sched_switch và không định vị native lock. CPU saturation, middleware blocking, Python GIL, executor interference và rendering contention vẫn là giả thuyết. Không thay executor, QoS hay watchdog.

## Strict zero-only outcome

Snapshot owner_at_gate ở monotonic 9548,275194805 s ghi một publisher final, GID 010ffb465203bf350000000000001a03, node/namespace unknown. Supervisor PID 850 còn sống tại snapshot. Cùng lúc candidate owner là policy_navigation_probe. Hệ thống dừng vì danh tính owner chưa xác nhận, không phải vì phát hiện nhiều publisher. Node name unknown có thể liên quan discovery, nhưng trace chưa chứng minh cơ chế đó.

Supervisor hoàn tất 57 publish call/return, mọi payload zero. Publish median wall 0,176076 ms, max 0,703729 ms và CPU của mẫu lớn nhất 0,703369 ms. Không có arm_transition. Watchdog không ghi wheel_targets_zero=false. Lần publish return cuối ở 9548,274068494 s. Watchdog expired ở 9548,575290083 s với age 300,055 ms, sau check owner khoảng 300,095 ms và sau final publish khoảng 301,222 ms. Vì vậy expiration mới xảy ra sau abort/cleanup khi supervisor ngừng refresh. Không gán nó là failure publish khi đang armed. Strict run vẫn FAIL bởi owner gate.

Không có explicit stop request chủ động trước assertion, nên cleanup lease expiry là hành vi fail-closed đã quan sát. Báo cáo không chuyển strict run thành PASS vì cleanup hoạt động.

## Readiness verification và regression

155 pytest PASS trong ai/evidence/scheduling_diagnosis/pytest.log. Bộ test hiện tại có stale source 400 ms, dấu trước epoch, future/NaN/missing/duplicate timestamp, và valid timestamp cho phép explicit arm offline. Runtime của lượt này chưa đến service arm. Fresh explicit zero-only arm trong runtime_latency/strict vẫn là evidence lượt trước, không được tính là test hiện tại. Reset/re-arm current code NOT RUN vì owner gate fail.

Cùng mô phỏng WSL boot, wall watchdog là steady_clock và supervisor monotonic. Boot ID trong event logs được giữ. Status ROS hiện không chứa boot ID hoặc global epoch token, nên deployment ngoài cùng kernel chưa được xác minh. Epoch timestamp-boundary logic giữ nguyên.

Hai ROS package build PASS, py_compile PASS, git diff --check PASS. regression.exit ghi exit 0. Các lệnh chính xác nằm trong regression.sh và run.sh. run.sh chỉ chạy strict với domain 96, candidate endpoint không phát command và không có auto-arm. Root scheduler invocation dùng scheduler.py với thư mục scheduler và partition nêu trên. Các script thu dữ liệu mới cũng được py_compile ở review cuối.

## Overhead và trạng thái Git

Ftrace filter bị sai namespace, vì vậy không đủ cơ sở định lượng overhead trên target. Sampler đọc /proc và ghi file riêng ngoài callback. Những thread khác trùng kernel PID vẫn tạo event nên chưa chứng minh mức interference của tracing. Không có healthy run dùng để tuyên bố nguyên nhân lịch sử đã được sửa. Không kéo dài sang chu kỳ chẩn đoán khác.

Branch feat/gazebo-policy-adapter, HEAD 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158. Không commit vì mandatory gate FAIL và scheduler evidence chưa đầy đủ. Exact status/diff trong ai/evidence/scheduling_diagnosis/git-status.txt và git-diff-stat.txt. Mọi evidence trước được bảo toàn. Ngưỡng watchdog 300 ms, emergency-stop 0,85 s, PPO/SAC motion và qualification 10 lượt đều không được thay đổi/thực thi.
