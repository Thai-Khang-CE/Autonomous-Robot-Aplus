# B87–B92: phân tích độ trễ phân phối lệnh

**Trạng thái mới 2026-12-08:** clock-rate conflict WSL đã được đo/sửa;10/10 strict zero-only và bounded PPO/SAC/fault/fallback PASS trên các profile ghi rõ. Historical304.510ms/318.592ms/rclpy root causes vẫn UNRESOLVED. [Báo cáo hiện hành và giới hạn](wsl_clock_rate_remediation.md). Các quyết định dưới đây là lịch sử của investigation, không relabel bằng PASS mới.


## Kết luận: BLOCKED

`policy_checked_10` ghi watchdog `expired`, command age 304.510 ms, simulation time 3.721 s, paused=0 tại monotonic wall khoảng 23259.3. Watchdog nhận stop event `preflight-49770` tại wall 23260.392486, sau expiration. Watchdog giữ wheel targets zero.

`preflight_final_commands.csv` ghi zero lúc 23255.47138036 rồi 23260.399229453, cách nhau 4.928 s. Đây là observer receipt, không phải thời điểm supervisor publish; executor của harness có thể bị block. Không thể kết luận supervisor đã ngừng publish. Không có sequence/timestamp tại supervisor publish, ROS-Gazebo bridge, Gazebo receive hay lease refresh từng message. Các zero Twist không thể ghép duy nhất theo payload.

| Sự kiện | Clock/domain | Bằng chứng và giới hạn |
|---|---|---|
| Cuối cùng refresh ước tính | Gazebo monotonic | expiration 23259.3 trừ age .304510 ≈23258.99549; log wall làm tròn, không có sequence |
| Observer nhận zero | Probe monotonic | 23255.47138036, rồi 23260.399229453; không phải publish trace |
| Stop request trigger | Không có correlated trigger log | Không xác lập chính xác; `preflight_stop_event.json` không tồn tại do assert fail trước khi ghi |
| Expiration | Gazebo monotonic | 23259.3, age 304.510 ms, sim 3.721 s |
| Stop event downstream | Gazebo monotonic | 23260.392486; status sau đó khoảng sim 4.103 s |
| Shutdown | ROS log wall epoch | SIGINT khoảng 1796195784.966; không so sánh số học với monotonic |
| Lifecycle | process logs | cleanup sau FAIL; không thấy bridge restart trước expiration |

Watchdog `wall` và `sim` được ghi riêng. ROS launch epoch khác monotonic nên không trừ chéo. Từng tiến trình chưa lưu boot ID; do đó hiện chưa đủ chứng minh đồng clock monotonic xuyên tiến trình. Nguyên nhân có thể nằm ở publisher, DDS/bridge, Gazebo receipt, watchdog processing hoặc scheduling; chưa có bằng chứng phân biệt. Không sửa code theo suy đoán.

## B87 instrumentation delta

`ai/src/robot_aplus_rl/command_trace.py` and `ros_command_supervisor.py` now enqueue nonblocking trace events for timer start/end, local `/cmd_vel` publish call/return, downstream status, arm, stop and shutdown. Records include monotonic nanoseconds, Linux boot ID, PID and a supervisor-local sequence; timer events also include elapsed interval and simulation time. A standalone writer smoke test emitted two JSONL records with matching boot ID/PID and increasing monotonic stamps. This validates serialization/append plumbing only; it does not validate ROS publication or cross-process correlation. `ros2 trace` is unavailable in the installed Jazzy CLI (the `trace` verb is not registered).

No Gazebo watchdog/bridge receipt logger was added, so Part B instrumentation is incomplete. No Gazebo/preflight reproduction was run after this change.

## Kết quả instrumentation B87

Logger phía Python supervisor và Gazebo watchdog đã được nối vào trace trong lượt `instrumentation_zero_4` (partition/domain riêng). Cả hai ghi `CLOCK_MONOTONIC`, cùng Linux boot ID `37d1b6c8-882d-4b4b-bc64-c50ee431c98c`, PID riêng và sequence local không gap. Timestamps overlapping trong cùng boot xác nhận clock domain cùng WSL kernel; sim time riêng trong field `sim_ns`.

- Supervisor: 399 publish call/return; khoảng publish trung vị 19.815 ms, lớn nhất 52.761 ms. 181 timer callbacks; interval lớn nhất 52.558 ms, execution lớn nhất 3.204 ms. Call-to-return publish lớn nhất 1.317 ms.
- Watchdog: 93 command receive và 93 lease refresh. Receive gap lớn nhất 103.419 ms; refresh gap lớn nhất 103.063 ms; tuổi lease trước refresh tối đa 103.420 ms. Không có expiration. Trace drop summary `dropped=0` và sequence gaps 0.
- Zero preflight script PASS; final command CSV có 1 row quan sát được, không nonzero. Script log/trace đầy đủ trong `ai/evidence/subscription_recovery/instrumentation_zero_4/`.

Sequence watchdog cùng mutex bao quanh callback cho phép map event receive sang refresh kế tiếp trong callback (đã kiểm sequence liền kề/no gaps). Không có end-to-end message ID để ghép từng ROS publish với một Gazebo receive. Tần suất observed ROS publish (399) và Gazebo receive (93) khác nhau; không thể chỉ từ đó xác định bridge drop/coalesce vì không có bridge instrumentation. **Bridge timestamp vẫn UNOBSERVED.** Do đó trace xác nhận không có sender/receiver gap gần 300 ms trong lượt mới này, nhưng không giải thích được historical 304.510 ms run.

Hai lượt instrumentation trước được giữ nguyên: lượt 2/3 cho thấy sequence drops và Gazebo shutdown abort do logger thread không được join; logger lifecycle đã được sửa sau các lỗi đó. Không xóa các raw files.

Bản cuối có hai run zero-only đạt điều kiện harness: `instrumentation_zero_4` dùng để xác minh chuỗi publish/receive/refresh sạch, và `instrumentation_zero_5` xác minh stop event ID được ghi. Run 5 vẫn không có expiry; nhưng trace supervisor thiếu một `publish_return` ở lúc shutdown, nên chỉ run 4 được dùng cho interval/complete-log statistics. Đây không phải 10-run reliability acceptance. Trace run 2/3 có SIGABRT do logger thread lifecycle và giữ nguyên làm failed instrumentation evidence.

## Phân tích lại 399 lần publish trong instrumentation_zero_4

Cùng boot 37d1b6c8-882d-4b4b-bc64-c50ee431c98c, đồng hồ monotonic của Linux. Launch ghi bridge PID 1185 nhận ROS `/cmd_vel` kiểu geometry_msgs/msg/Twist và chuyển sang `/model/robot_aplus/cmd_vel` kiểu gz.msgs.Twist. Watchdog trong Gazebo PID 1183. Snapshot ROS ghi publisher duy nhất command_safety_supervisor PID 1326, GID 010ffb462e05a19f0000000000001a03. Bridge và Gazebo đều kết thúc sạch trong lượt này.

| Cửa sổ thời gian monotonic (ns) | Supervisor gọi / hoàn tất publish | Watchdog ghi nhận / refresh |
|---|---:|---:|
| Trước lần nhận đầu tiên 1742533550796 | 1 / 1 | 0 / 0 |
| Từ lần nhận đầu đến lần cuối 1747131289107, gồm cả hai đầu | 92 / 92 | 93 / 92 |
| Sau lần nhận cuối đến trước stop 1747142899481 | 0 / 0 | 0 / 1 |
| Từ stop trở đi | 306 / 306 | 0 / 0 |

Trước stop, tổng cộng 93 lần publish hoàn tất và 93 lần refresh. Sau stop, supervisor tiếp tục gửi zero. OnCommand kiểm tra latch và return trước dòng ghi command_receive. Chênh lệch tổng 306 được giải thích bằng phạm vi ghi sự kiện. Các callback đã vào watchdog sau khi latch, nếu có, nằm ngoài thống kê của logger. Khoảng cách giữa các chuỗi sự kiện cho biết nhịp xử lý trong từng tiến trình. Twist không có định danh xuyên bridge để suy ra độ trễ của từng lệnh. Field sim_ns của callback trong dữ liệu cũ chỉ cập nhật khi reset, nên chỉ dùng monotonic cho phân tích này.

Dữ liệu căn cửa sổ nằm trong `ai/evidence/subscription_recovery/bridge_delivery/historical_alignment.json` và CSV cùng thư mục. Với policy_checked_10, phép đo duy nhất tại thời điểm hết hạn vẫn là tuổi lệnh 304,510 ms ở watchdog. Lần nhận stop sau đó và khoảng hở 4,928 s ở observer không định vị được chặng gây trễ.

### Kết quả bridge chẩn đoán 1.0.25

Trong lượt strict độc lập, supervisor hoàn tất 441 lần publish zero. Bridge PID 2505 ghi đủ 418 callback. Mỗi callback chuyển đổi xong và Gazebo Publish trả true. Có 24 lần publish ROS hoàn tất trước callback đầu tiên dù bridge đã tạo subscription. Từ publish đầu đến callback đầu khoảng 1,151 s. Sự khác biệt về số đếm xuất hiện ngay trong cửa sổ khởi động phía trước callback ROS của bridge. Thời điểm DDS ghép hai endpoint và định danh từng message chưa được ghi. Sau lần nhận đầu ở watchdog đến hết phiên, số đếm từng cửa sổ của supervisor và bridge khớp. Trước khi latch, watchdog ghi 104 lần nhận và 104 refresh. Sau stop, bridge vẫn chuyển tiếp 314 lệnh zero và watchdog đi qua nhánh return trước trace. Dữ liệu này định vị được sai khác của lượt mới. Trace lịch sử thiếu các mốc tương ứng để quy nguyên nhân hết hạn 304,510 ms cho cùng hiện tượng.

## Cập nhật qualification startup/pre-arm

Lượt mới strict_1 trong ai/evidence/startup_readiness FAIL tại command age 300,506 ms trước arm. Supervisor từ chối yêu cầu arm duy nhất vì downstream expired. Publish sequence 5 có khoảng call-to-return 318,592 ms, bridge callback interval 365,655 ms. Chuỗi dừng tại lượt 1. Sáu test mới sửa stale-source watchdog readiness, toàn bộ 155 pytest và hai ROS package build PASS. Gate 1 vẫn BLOCKED. Lỗi lịch sử 304,510 ms vẫn UNRESOLVED. Xem command_startup_readiness.md và prearm_reliability_qualification.md để phân biệt readiness correction, failure runtime mới và những kiểm tra chưa chạy.

## Chu kỳ chẩn đoán CPU và wall time

Xem runtime_latency_analysis.md cùng ai/evidence/runtime_latency. Đã sửa cách diễn đạt về bridge trong failure startup cũ. 365,655 ms là khoảng giữa callback entry, callback kế tiếp chỉ 0,111 ms. Chu kỳ mới có hai fixture instrumentation và một strict zero-only PASS, explicit arm accepted với status nguồn mới khoảng 23,464 ms. Max lease age strict 206,277 ms. 155 pytest và hai build ROS PASS trên code hiện tại. Nguyên nhân runtime cũ và historical expiration 304,510 ms vẫn UNRESOLVED. Gate 1 BLOCKED cho chuyển động và chuỗi 10-run riêng NOT RUN. Chưa có correction runtime nào được áp dụng.


## Cập nhật qualification và lifecycle

Attempt zero-only mới ở ai/evidence/prearm_qualification_finalized dừng tại run_02: run_01 PASS đầy đủ, run_02 FAIL lifecycle/evidence, run_03–10 NOT RUN. Lease max run_01 114,420 ms, run_02 140,857 ms, không ghi expiration; không nonzero. Run_02 launch return 2, Gazebo orphan và thiếu watchdog summary khiến Gate 1 BLOCKED. Không coi đây là watchdog failure trong armed window. Historical expiration 304,510 ms và publish latency 318,592 ms vẫn UNRESOLVED. Xem evidence_finalization_verification.md. Sau failure, helper cleanup được sửa offline để chờ cả active process group; 161 pytest và hai ROS builds PASS, py_compile/diff check PASS. Không chạy lại integration sau sửa, không commit hoặc motion.


## Probe runtime không lệnh sau yêu cầu tiếp tục

Xem shutdown_runtime_verification.md và ai/evidence/shutdown_runtime_diagnosis. Hai probe không supervisor/arm/velocity publisher xác minh Gazebo/watchdog shutdown và group cleanup. Public launch events ở probe 02 đồng thời ghi robot_state_publisher exit -2 sau teardown. Harness summary PASS không đủ strict clean-exit acceptance: independent review ghi FAIL và dừng thêm Gazebo. Không có pre-arm watchdog fault hoặc nonzero commands. Gate 1 BLOCKED, qualification mới và motion NOT RUN. 161 pytest, hai ROS builds, py_compile và diff check PASS trong lượt mới. Historical latency và Gazebo hang/code2 vẫn UNRESOLVED; không sửa production code hoặc historical evidence trong lượt này.


## Bản sửa single shutdown owner được xác minh

Xem shutdown_owner_verification.md và ai/evidence/rsp_signal_diagnosis. Native actual RSP chứng minh group SIGINT tạo ba đường delivery (harness, timeout, ROS CLI), trong khi leader chỉ có một. Đã sửa harness để pidfd_send_signal đến verified CLI child, giữ GNU timeout/group fallback và mọi safety limits. 168 pytest, hai ROS builds, native single-delivery proof và independent fallback PASS. Một strict zero-only integration trên cấu hình thật PASS, lease age lớn nhất tại receive 128,815 ms; all commands zero, correlated stop, trace drop0 và all child clean exit. Lỗi cấu hình prefix ban đầu được giữ riêng, rejected trước ROS/Gazebo; không có runtime retry. Historical failures vẫn UNRESOLVED. Chưa có qualification 10/10 hoặc motion trên bản sửa ở thời điểm review này.

## Bằng chứng shutdown supervisor từ qualification attempt mới

Trace `ai/evidence/prearm_shutdown_owner_qualification/run_01/supervisor.log` cho thấy một lỗi cleanup xảy ra **sau correlated stop**: SIGINT interrupt `rclpy.spin`; nhánh `finally` qua `rclpy.ok()` rồi `_publish(Velocity())` gọi `count_publishers()` trên context đã invalid, phát `RCLError`. Vì exception thoát trước khi trace writer đóng, validator không có Python summary. Điều này chứng minh lỗi cuối vòng đời/đầy đủ evidence của run này; không xác định được nguồn các latency cũ và không phải bằng chứng rằng bridge hoặc watchdog trễ.

Trong cùng run đã ghi 474 publish-call/return đều zero, max Gazebo watchdog receive age 109.191 ms, correlated stop `preflight-459` ack, watchdog summary 230 events/dropped=0/no expiration recorded. Do Python summary thiếu, không coi Python tail đầy đủ. Qualification kết quả FAIL; các run kế tiếp NOT RUN. Bản sửa teardown chỉ có offline regression tới hiện tại, chưa có trace production sau sửa. Historical 304.510 ms expiration và 318.592 ms publish latency tiếp tục UNRESOLVED.

## Sau sửa cleanup: command path và lifecycle run mới

Trong `ai/evidence/postfix_shutdown_qualification_guarded/run_01`, supervisor summary hoàn chỉnh xác nhận 472 publish call/return đều zero, dropped=0. Watchdog trace nhận 114 lệnh và refresh 114 lần; max `command_age_ms` 124.050 ms, không có `watchdog_expired` record. Stop event `preflight-644` trigger/received/ack được ghi riêng. Không suy ra movement; final command và wheel target được giữ zero.

Supervisor SIGINT cleanup integration: exit 0, Python trace 1937 records complete/dropped=0. Đây xác nhận bản sửa check-then-use cleanup trong một runtime integration. Strict run tổng thể vẫn FAIL: Gazebo server không hoàn tất shutdown; bridge/RSP child thoát, gz-1 không kết thúc sau SIGINT và SIGTERM, harness fallback sau 7 s phát SIGKILL. Launcher return -9, watchdog plugin Stop summary không có. Lỗi lifecycle này là gate blocker; nguyên nhân bên trong Gazebo shutdown chưa xác định. Không đổi grace hoặc ngưỡng watchdog, và không gán lỗi này cho historical 304.510 ms/318.592 ms.


## Cập nhật xác minh Gate 1

Xem [timeline khi hết lease và kết quả observer](b1b_gate_resolution_2026-12-06.md). Sự kiện run 06 có publish bị chặn và bridge callback gián đoạn cùng đồng hồ. Nguyên nhân riêng của 304,510 ms vẫn UNRESOLVED.
