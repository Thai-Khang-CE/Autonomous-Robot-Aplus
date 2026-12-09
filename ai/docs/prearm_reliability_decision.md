# B87–B92: quyết định độ tin cậy pre-arm

**Trạng thái mới 2026-12-08:** clock-rate conflict WSL đã được đo/sửa;10/10 strict zero-only và bounded PPO/SAC/fault/fallback PASS trên các profile ghi rõ. Historical304.510ms/318.592ms/rclpy root causes vẫn UNRESOLVED. [Báo cáo hiện hành và giới hạn](wsl_clock_rate_remediation.md). Các quyết định dưới đây là lịch sử của investigation, không relabel bằng PASS mới.


## FAIL / BLOCKED

Điều kiện 10/10 strict zero-only chưa đạt: kết quả gần nhất 9/10, với expiration tại 304.510 ms so với watchdog limit 300 ms. Watchdog fail-closed và giữ zero wheel targets. RuntimeError rclpy lịch sử chưa được giải thích.

| Hạng mục | Kết quả |
|---|---|
| Bảo toàn working tree và historical failures | PASS |
| Timeline expiration và stop event một phần | PASS; trigger/refresh chưa correlated |
| Phân biệt ROS publish với downstream delivery | FAIL / trace chưa có |
| Owner snapshots | PASS tại snapshot; liên tục chưa chứng minh |
| 10 preflight mới sau instrumentation/correction | NOT RUN; dừng theo mandatory failure |
| 300 ms watchdog / 0.85 s stop threshold | PASS: không đổi |
| Pytest | NOT RUN: venv hiện tại không có pytest; system Python thiếu gymnasium |
| ROS build | IN PROGRESS/UNVERIFIED: CMake discovery treo WSL p9_client_rpc hơn 1 phút; chưa có exit code |
| git diff --check | PASS sau sender instrumentation |
| Actual ROS/Gazebo trace smoke | NOT RUN; writer unit smoke only |
| PPO/SAC, nonzero, training, benchmark | NOT RUN |

Mở lại Gate 1 chỉ sau khi trace correlated nonblocking xác định được chặng mất refresh và 10/10 strict zero-only độc lập PASS, không đổi giới hạn. Giữ unresolved subscription RuntimeError riêng cho tới khi tái hiện và nhận diện được.



## B87 cập nhật sau phục hồi môi trường và trace

Một strict zero-only run instrumented (`instrumentation_zero_4`) PASS: 0 expiration, max command age 103.420 ms, 0 trace drops, 0 sequence gaps, cùng boot ID giữa supervisor/Gazebo. Historical 9/10 và 304.510 ms expiration vẫn giữ nguyên. Chưa có root-cause correction được xác lập; vì vậy **không chạy thêm 9 run** và Gate 1 vẫn BLOCKED. Trace có thể phân biệt supervisor publish cadence với aggregate Gazebo receipt cadence nhưng bridge event còn unobserved, và không có ID xuyên payload.

Kiểm tra cuối: 149 pytest PASS; 2 ROS packages build PASS; py_compile PASS; git diff --check PASS. Không có PPO/SAC hoặc nonzero command.

### Tổng hợp cuối

Hai lượt cuối instrumented strict zero-only (`instrumentation_zero_4`, `instrumentation_zero_5`) trả về PASS; cả hai không ghi expiration và mọi command CSV được ghi đều zero. Lượt 4 có complete supervisor publish call/return, 93/93 watchdog receive-refresh, 0 drop/gap, max receiver gap 103.419 ms. Lượt 5 xác nhận stop ID `preflight-523`, nhưng thiếu một supervisor publish-return lúc shutdown. Runs instrumentation 1–3 có trace thiếu/drop hoặc Gazebo destructor abort và không tính là verification PASS. Không đạt 10/10 và không có root fix; blocker lịch sử 304.510 ms chưa được giải thích.

Kết quả hồi quy mới nhất: **149 pytest PASS** (lệnh có ROS Python path và audit venv hiện hữu), **2 ROS package build PASS**, `py_compile PASS`, `git diff --check PASS`. Xem `ai/evidence/subscription_recovery/pytest_b87_final.log`, `colcon_b87_final.log`, `instrumentation_zero_4/` và `instrumentation_zero_5/`.

### Quyết định sau khi quan sát trực tiếp bridge

**Gate 1 BLOCKED.** Task D PASS với probe_lifecycle. Task E PASS trong một lượt strict zero-only độc lập, stop preflight-2430, một owner ROS và một publisher Gazebo trên từng nhánh ở các snapshot. Không có expiration trong lượt này. Historical FAIL tại 304,510 ms và lỗi rclpy lịch sử vẫn UNRESOLVED. Giới hạn 300 ms và 0,85 s đang có hiệu lực. Deadline dừng khi đang di chuyển không được thử trong lượt zero-only. Chưa có sửa lỗi đường lệnh dựa trên nguyên nhân đã chứng minh. Chuỗi 10 lượt sau sửa, kiểm tra chuyển động và SAC/PPO đều NOT RUN.

Hồi quy hiện tại PASS gồm 149 pytest, build robot_aplus_description và robot_aplus_simulation, py_compile và git diff --check. Lệnh, exit code, Git status, diff stat, bằng chứng lỗi và kết quả từng lượt ở ai/evidence/subscription_recovery/bridge_delivery. Bản overlay chẩn đoán được build ngoài checkout dự án. Working tree còn nhiều thay đổi và bằng chứng chưa commit từ các lượt trước.

## Cập nhật qualification startup/pre-arm

Lượt mới strict_1 trong ai/evidence/startup_readiness FAIL tại command age 300,506 ms trước arm. Supervisor từ chối yêu cầu arm duy nhất vì downstream expired. Publish sequence 5 có khoảng call-to-return 318,592 ms, bridge callback interval 365,655 ms. Chuỗi dừng tại lượt 1. Sáu test mới sửa stale-source watchdog readiness, toàn bộ 155 pytest và hai ROS package build PASS. Gate 1 vẫn BLOCKED. Lỗi lịch sử 304,510 ms vẫn UNRESOLVED. Xem command_startup_readiness.md và prearm_reliability_qualification.md để phân biệt readiness correction, failure runtime mới và những kiểm tra chưa chạy.


## Cập nhật qualification và lifecycle

Attempt zero-only mới ở ai/evidence/prearm_qualification_finalized dừng tại run_02: run_01 PASS đầy đủ, run_02 FAIL lifecycle/evidence, run_03–10 NOT RUN. Lease max run_01 114,420 ms, run_02 140,857 ms, không ghi expiration; không nonzero. Run_02 launch return 2, Gazebo orphan và thiếu watchdog summary khiến Gate 1 BLOCKED. Không coi đây là watchdog failure trong armed window. Historical expiration 304,510 ms và publish latency 318,592 ms vẫn UNRESOLVED. Xem evidence_finalization_verification.md. Sau failure, helper cleanup được sửa offline để chờ cả active process group; 161 pytest và hai ROS builds PASS, py_compile/diff check PASS. Không chạy lại integration sau sửa, không commit hoặc motion.
