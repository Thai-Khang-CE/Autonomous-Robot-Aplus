# B87–B92: xác minh refresh watchdog

**Trạng thái mới 2026-12-08:** clock-rate conflict WSL đã được đo/sửa;10/10 strict zero-only và bounded PPO/SAC/fault/fallback PASS trên các profile ghi rõ. Historical304.510ms/318.592ms/rclpy root causes vẫn UNRESOLVED. [Báo cáo hiện hành và giới hạn](wsl_clock_rate_remediation.md). Các quyết định dưới đây là lịch sử của investigation, không relabel bằng PASS mới.


Nguồn: `ai/evidence/subscription_recovery/policy_checked_10/` (launch, watchdog, supervisor, endpoint/owner snapshots, clock, command CSV và Gazebo topic snapshots).

- Timeout giữ nguyên **300 ms**. Watchdog phát `expired` ở tuổi 304.510 ms, sim 3.721 s, paused=0; wheel targets zero.
- CSV chỉ có command zero nhưng không có sequence ID; không thể gắn một payload với lần refresh lease cụ thể.
- ROS snapshot cho thấy một `/cmd_vel` publisher là `command_safety_supervisor`; Gazebo snapshots có một publisher trên các topic đã kiểm tra. Snapshot không chứng minh liên tục ownership hoặc receipt.
- Stop event `preflight-49770` tới sau expiration; latch fail-closed vẫn giữ.
- Chưa có trace tương quan tại ROS publish, bridge output, Gazebo callback và watchdog lease refresh. Chưa tách được delay theo chặng.

Loạt strict trước đó `policy_checked_1..10`: **9 PASS / 1 FAIL**. Không chạy thêm lượt vì failure là điểm dừng safety. Ngưỡng stop 0.85 s không được đo trong preflight zero-only và không thay đổi.

Instrumentation cần ghi CLOCK_MONOTONIC, PID, boot ID, sequence/counter, simulation timestamp, state và event tại supervisor publish/timer, bridge nếu quan sát được, Gazebo receive, watchdog refresh/expiration, arm/disarm/stop. Với Twist không có sequence, dùng side-channel chỉ khi thứ tự correspondence được kiểm định; không match theo zero payload. Logger cần bounded queue/async flush để tránh block safety callback và giữ buffer khi process kết thúc bất thường.

## Instrumentation check trong B87

Sender-side async trace was added to supervisor timer, publisher call/return, arm/stop and downstream status. Standalone JSONL smoke: PASS for monotonic_ns, boot_id, PID, local sequence and append. Actual ROS/Gazebo sender-to-receiver path: NOT RUN. Watchdog and bridge instrumentation is absent; `ros2 trace` unavailable. Vì thế dữ liệu hiện chưa đủ để mở preflight.

## Lượt instrumentation zero-only hoàn chỉnh

`instrumentation_zero_4` PASS: 93/93 `command_receive` có 93 `lease_refresh`, sequence 1..188 liên tục (188 events tổng cộng gồm configure/stop); `watchdog_trace_summary dropped=0`; không có watchdog expiration. Monotonic timestamps có cùng boot ID với 399 supervisor publish events. `command_receive` lưu tuổi lease ngay trước lần refresh; max 103.420 ms. `lease_refresh` ghi sau cập nhật `received_`, age=0. Simulation timestamp/epoch tách riêng.

Gazebo plugin trace ghi async qua writer thread và bounded queue. Queue mutex chỉ bảo vệ enqueue/swap; file I/O không nằm trên safety callback. Queue có hard cap 4096 và bộ đếm drops; sequence gaps/drop summary được dùng để từ chối trace thiếu. Bằng chứng shutdown sạch: `watchdog_trace_summary ... dropped=0`, không có SIGABRT trong lượt 4. Lượt 2/3 cũ abort vì destructor chưa join writer; đã giữ nguyên làm evidence của lỗi instrumentation.

Supervisor trace không mang ID qua Twist. Không ghép payload zero. Bridge forwarding event không instrumented; ranh giới unobserved. ROS `ros2 trace` command chưa cài/đăng ký. Do đó interval analysis có thể loại trừ sender publish gap lớn trong lượt 4 và xác nhận downstream receive/refresh đều dưới ngưỡng; không tách được DDS so với bridge.

Run `instrumentation_zero_5` thêm: event `stop_request_received` ghi đúng `preflight-523`; 94 command receives / 94 lease refreshes; max receive gap 124.171 ms; zero expiration; sequence gaps 0. Watchdog trace summary `dropped=0`. Run 5 supervisor logger có một publish call thiếu return trong shutdown trace, do đó run 4 vẫn là nguồn chính cho completeness.

### Kiểm chứng trực tiếp bridge

Trong probe_lifecycle, 413 callback hoàn tất đủ sáu mốc. Trong strict, 418 callback hoàn tất đủ sáu mốc. Cả hai lượt có chuỗi bridge liên tục, cùng boot ID với hai tiến trình còn lại, callback shutdown của ROS và launch xác nhận process thoát sạch. Bộ ghi dùng vùng nhớ dùng chung cấp phát trước. Sáu mốc mất trung bình 1,56–3,41 µs trong microbenchmark. Trong strict thời gian callback thực có trung vị 151 µs và cực đại 3,260 ms. Chi phí tăng thêm cho toàn bộ hệ mô phỏng chưa được đo đối chứng. Tuổi lease lớn nhất lần lượt 147,410 và 113,266 ms. Watchdog báo dropped=0.

Strict ghi khoảng cách cực đại trước stop là 75,127 ms tại supervisor, 57,069 ms tại callback bridge, 57,011 ms tại Gazebo Publish return, 113,264 ms tại watchdog receive và 113,224 ms tại refresh. Các cực đại có thể thuộc các thời điểm khác nhau. CSV căn cửa sổ, trace nhị phân, parser và log gốc nằm trong ai/evidence/subscription_recovery/bridge_delivery.

Lượt probe đầu dừng trước supervisor do PATH thiếu gz. Lượt probe_verified có 433 callback đầy đủ nhưng không ghi được destructor của handle dù launch xác nhận bridge thoát sạch. Lượt probe_lifecycle dùng thêm callback shutdown của ROS để kiểm chứng kết thúc. File đo giữ cả hai lần chưa đạt. Thử độc lập _exit(73) xác nhận sáu record đã ghi vẫn đọc được sau khi tiến trình thoát bất thường.

## Cập nhật qualification startup/pre-arm

Lượt mới strict_1 trong ai/evidence/startup_readiness FAIL tại command age 300,506 ms trước arm. Supervisor từ chối yêu cầu arm duy nhất vì downstream expired. Publish sequence 5 có khoảng call-to-return 318,592 ms, bridge callback interval 365,655 ms. Chuỗi dừng tại lượt 1. Sáu test mới sửa stale-source watchdog readiness, toàn bộ 155 pytest và hai ROS package build PASS. Gate 1 vẫn BLOCKED. Lỗi lịch sử 304,510 ms vẫn UNRESOLVED. Xem command_startup_readiness.md và prearm_reliability_qualification.md để phân biệt readiness correction, failure runtime mới và những kiểm tra chưa chạy.


## Cập nhật qualification và lifecycle

Attempt zero-only mới ở ai/evidence/prearm_qualification_finalized dừng tại run_02: run_01 PASS đầy đủ, run_02 FAIL lifecycle/evidence, run_03–10 NOT RUN. Lease max run_01 114,420 ms, run_02 140,857 ms, không ghi expiration; không nonzero. Run_02 launch return 2, Gazebo orphan và thiếu watchdog summary khiến Gate 1 BLOCKED. Không coi đây là watchdog failure trong armed window. Historical expiration 304,510 ms và publish latency 318,592 ms vẫn UNRESOLVED. Xem evidence_finalization_verification.md. Sau failure, helper cleanup được sửa offline để chờ cả active process group; 161 pytest và hai ROS builds PASS, py_compile/diff check PASS. Không chạy lại integration sau sửa, không commit hoặc motion.
