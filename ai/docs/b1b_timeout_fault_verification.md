# B1b SAC timeout-fault verification

## Cập nhật hiện hành — abort và fault recovery đã tái kiểm định

**PASS cho cổng bounded smoke/fault trên fixture đã thử**: 10/10 phiên zero-only độc lập trên cùng fingerprint; 1.149 final commands đều zero; max lease age 165,674 ms < 300 ms; deadline abort tới pose E-stop lớn nhất 33,636 ms. Moving-stop mới PASS 16,161/18,940 ms (Gazebo/odometry). SAC inference timeout dừng 138,507/204,346 ms; PPO mất LiDAR dừng 248,539/329,282 ms; cả hai phục hồi input mà không tự arm/chuyển động lại. Ngưỡng stop 0,85 s và simulation dwell 0,20 s giữ nguyên.

Đã thay client abort khởi chạy muộn bằng native client độc lập chuẩn bị trước arm, ghi actual request boundaries và đợi đủ dữ liệu sau latch. Lần timeout_03 vẫn FAIL; wrapper/validator lỗi và batch domain 233 đều được bảo toàn, không cộng dồn thành PASS. Chi tiết nguyên nhân, giới hạn và regression 412 PASS: [kiểm định independent abort](independent_abort_timing_verification.md). Raw tổng hợp: [current_evidence_audit.json](../evidence/b1b_fault_closure_current_20261208/abort_path_diagnosis/current_evidence_audit.json).

Lỗi watchdog 304,510 ms, publish 318,592 ms và rclpy lịch sử vẫn UNRESOLVED. Kết quả mới đóng blocker cụ thể về E-stop observation và fault recovery trên cấu hình bounded đã thử; chưa chứng minh hoàn tất navigation tới đích hoặc benchmark Stage C. Cấu hình Stage C có tải Nav2/world khác phải được xác minh tương ứng. Các quyết định PASS/FAIL/BLOCKED bên dưới là lịch sử, đọc theo run/fingerprint của chúng.

## Hồ sơ được giữ từ các lượt trước


## Quyết định

**Gate B1b hiện BLOCKED / NOT REVERIFIED.** Preflight zero-only trên fingerprint hiện hành PASS, nhưng lượt SAC timeout-fault kế tiếp kết thúc FAIL trước khi lưu kết quả hoàn chỉnh. Offline replay xác nhận nhánh dừng chính (supervisor phát zero khi candidate stale) đạt giới hạn dừng ban đầu; nhánh independent E-stop chưa được đo đầy đủ bằng pose/odometry sau khi latch. Không chạy thêm chuyển động trong chu kỳ này.

Lỗi lịch sử watchdog **304,510 ms**, publish **318,592 ms**, và lỗi subscription rclpy vẫn **UNRESOLVED**. Không kết quả mới nào giải thích hoặc xóa các lỗi đó. Không chạy navigation/benchmark Stage C.

## Cấu hình và bằng chứng nguồn

- Nhánh: feat/gazebo-policy-adapter; HEAD khi bắt đầu lượt: 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158.
- Run SAC: ai/evidence/b1b_fault_closure_current_20261208/timeout_03/.
- Fingerprint harness trong run_config.json: verify_policy_navigation.py SHA-256 731d2198094c177e7990d15372b9bed657e82691e5b5451272800b911a5a3968.
- Checkpoint SAC hiện có, không sửa/huấn luyện: SHA-256 9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54.
- Các trace supervisor/watchdog/Gazebo dùng CLOCK_MONOTONIC, boot ID 52dd9e54-ea03-480f-b64d-38c797ce6fe3; clock epoch 0. Không ghép message Twist theo payload zero.

## Timeline SAC timeout_03

| Sự kiện | Monotonic wall | Từ fault |
|---|---:|---:|
| Policy fault SIGSTOP worker, epoch 0 | 21094.080059 s | 0 |
| Supervisor quyết định stale_command | 21094.372555 s | 292,5 ms |
| Supervisor publish zero hoàn tất | 21094.374575 s | 294,5 ms |
| ROS reader quan sát zero | 21094.374914 s | 294,9 ms |
| Gazebo xác nhận wheel targets zero | 21094.389126 s | 309,1 ms |
| Odometry xác nhận đứng yên đủ dwell | 21094.445989 s | 365,9 ms |
| Mẫu ground-truth cuối trong snapshot harness | 21095.384361 s | 1,304 s |
| Watchdog/plugin ghi estop_request | 21095.488382 s | 1,408 s |

Offline reconstruction trên CSV dùng cùng tiêu chí và hằng số trong verify_stopping():

- Ngưỡng dừng: **0,85 s**; Gazebo **0,3091 s**, odometry **0,3659 s**.
- Dịch chuyển cực đại sau fault: **0,001659 m**, giới hạn **0,04 m**.
- Góc quay cực đại: **0,005378 rad**, giới hạn **0,03 rad**.
- Watchdog tuổi command lớn nhất sau fault: **70,355 ms**, giới hạn **300 ms**; watchdog expiration: **0**.
- Final nonzero command sau zero đầu tiên: **0**.

Đây là PASS của nhánh supervisor-stop trong offline replay, **không phải PASS của toàn lượt**.

## Nguyên nhân FAIL của lượt tích hợp

Run kết thúc với exit code **1**, tại verify_policy_navigation.py:1085, khi min(... emergency_stop ...) nhận tập rỗng. Harness chờ một khoảng wall cố định, sau đó đóng băng danh sách ground-truth trước khi service abort bất đồng bộ được ghi nhận. Plugin ghi E-stop **104,0 ms sau mẫu ground-truth cuối**, nên assertion không thể thấy trạng thái đó.

Process abort bắt đầu ở 21093.669443 s, được cấu hình sleep 0,90 s (mốc dự kiến 21094.569443 s); plugin ghi estop_request ở 21095.488382 s, tức **0,9189 s sau mốc dự kiến**. Mốc gửi request thật từ client CLI chưa được instrument riêng, nên không thể quy phần chênh này cho shell scheduling, CLI startup, Gazebo Transport hay callback plugin. Đây là khoảng cách quan sát được, không phải causal diagnosis.

Trong cleanup, harness gọi lại service, ghi fault_release.json và tiếp tục worker sau khi E-stop đã latch. Các thao tác cleanup không thay thế bằng chứng pose/odometry sau E-stop. Run không tạo fault_timeline.json, fault_recovery_start.json, fault_recovery_window.json hoặc result.json; tất cả trace gốc và probe_exit.txt vẫn được giữ. Audit ngoại tuyến: ai/evidence/b1b_fault_closure_current_20261208/timeout_03/offline_audit.json.

## Phân loại

| Mục | Kết quả |
|---|---|
| preflight_04: owner, epoch, downstream readiness, explicit arm, zero-only | **PASS** |
| Supervisor dừng stale SAC candidate; Gazebo/odometry dưới 0,85 s | **PASS — offline replay của nhánh dừng chính** |
| Toàn lượt timeout_03 | **FAIL** — thiếu trạng thái E-stop trong snapshot assertion |
| Independent E-stop sau fault: exact client-send → plugin → pose/odom | **BLOCKED / NOT VERIFIED** |
| Simulation-time recovery dwell sau fault | **NOT RUN** trong lượt này |
| PPO sensor-loss tiếp theo hoặc scenario khác | **NOT RUN**; dừng sau FAIL |
| Historical watchdog 304,510 ms / publish 318,592 ms / rclpy RuntimeError | **UNRESOLVED** |
| Pytest, ROS builds sau các chỉnh sửa hiện hành | **NOT RUN** |

## Hành động và giới hạn

Bản harness đã được sửa để đợi đủ **0,20 s simulation time** thay vì giả định wall-time tương đương; preflight_04 kiểm chứng phiên bản đó và PASS. Tuy nhiên, timeout_03 thất bại trước nhánh recovery dwell, vì vậy sửa đổi chưa được tích hợp chuyển động xác nhận. Không đổi watchdog 300 ms, stop 0,85 s, dwell 0,20 s, giới hạn tốc độ, QoS hoặc cơ chế arm.

Cần giữ Gate 1 đóng cho tới khi một chu kỳ được duyệt riêng đo được mốc phát service abort, callback E-stop, và trạng thái pose/odometry sau E-stop; mọi phép thử mới phải dùng session cô lập và dừng ở lỗi đầu tiên. Lượt này không chạy lại.
