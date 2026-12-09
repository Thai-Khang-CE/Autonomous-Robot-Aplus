# Chốt kiểm định kỹ thuật B1b trong Gazebo

**Quyết định hiện hành2026-12-08:** blocker tích hợp/startup đã được gỡ theo22 kiểm tra có chứng cứ;10/10 zero-only, bounded PPO/SAC/fault, supervisor/bridge SIGSTOP và SIGKILL đều đạt đúng phạm vi. [Trang trạng thái cổng hiện hành và raw evidence](b1b_gate_status.md). Full goal navigation/Stage C chưa hoàn tất; các trạng thái và failures dưới đây là lịch sử, không relabel.


## Cập nhật mới nhất — clock WSL và qualification đã sửa, 2026-12-08

**Runtime pre-arm blocker đã được gỡ trên profile có kiểm định.** Đo Windows QPC phát hiện WSL MONOTONIC chậm3.108% khi Ubuntu timesyncd chạy đồng thời Hyper-V implicit sync. Đã tắt timesyncd, giữ Hyper-V, không đổi clocksource/QoS/executor/safety limits. Cửa sổ cuối866.735s có rate error+102.55ppm.10/10 zero-only PASS trên cùng source fingerprint,1237 final commands toàn zero, max lease143.537ms; cooperative shutdown/trace complete, không forced kill.

Bounded arc và PPO/SAC0.8s có chuyển động thật, stop PASS. Correlated SAC E-stop mới dừng .026012/.053767s; SAC inference timeout .197447/.241749s; PPO LiDAR loss .289301/.360209s (Gazebo/odom), đều dưới .85s, no automatic re-arm.430 pytest,2 ROS package builds,67 Python compile và diff-check PASS hiện tại. Watchdog300ms, heartbeat250ms và stop.85s giữ nguyên.

**Phạm vi PASS là startup/bounded integration và các fault đã thử; toàn bộ B1b/Stage C chưa hoàn tất.** Goal chưa đạt; dài hơn/benchmark NOT RUN trong lượt này. Fallback supervisor/command-bridge SIGSTOP từ nonzero đã PASS mới: .311467/.336671s và .276607/.337303s, trước primary E-stop; no auto re-arm. SIGSTOP không được gọi là SIGKILL termination. Historical304.510ms/318.592ms/rclpy vẫn UNRESOLVED, không relabel FAIL. Các quyết định BLOCKED/PASS cũ phía dưới là lịch sử theo run/fingerprint.

[Phân tích root configuration, bảng toàn bộ kết quả, giới hạn và raw evidence](wsl_clock_rate_remediation.md) · [Tổng hợp có thể kiểm tra](../evidence/wsl_clock_rate_recovery_20261208/current_verification_summary_v2.json).


## Cập nhật hiện hành — shutdown và sender timer gap, 2026-12-08

**B1b vẫn BLOCKED vì runtime trước arm; shutdown đã qua10/10 zero-only.** Tái sử dụng Stop từ update thread cho validation model, pidfd chờ server exit, writer summary bắt buộc.1279 final commands của batch đều zero, max lease149.276ms, không forced kill. Full regression430PASS, hai ROS package build/py_compile/diff-check PASS; first regression setup failure được giữ.

PPO kế tiếp FAIL trước arm: watchdog311.737ms; có314.861ms không gọi publish, timer gap323.198ms; lần publish kế tiếp chỉ0.417ms.376 observed final commands đều zero và pose/targets không đổi. SAC sau failure NOT RUN. Chẩn đoán no-arm với native wait và `/proc` chưa tái hiện delay; không có runtime fix được chứng minh, không dùng run khỏe để xóa failure. Historical304.510ms/318.592ms/rclpy vẫn UNRESOLVED.

[Lifecycle và10-run evidence](cooperative_shutdown_verification.md) · [Runtime diagnosis, các lỗi tooling và raw traces](runtime_prearm_stall_analysis.md). Những quyết định ở các phần dưới là lịch sử theo run/fingerprint, không thay thế cập nhật này.


## Cập nhật hiện hành — validation handoff và shutdown

**Gate reliability còn BLOCKED.** Đã xác định/sửa việc native warmup đặt sau readiness và việc fsync arm token chặn heartbeat. Bản live-token có zero-only PASS và PPO/SAC 0,8 s đều có chuyển động, stop dưới 0,85 s. Tuy nhiên batch validation-world mới dừng **3 PASS / 1 FAIL / 6 NOT RUN**: Gazebo phải SIGKILL, thiếu writer summary; original runtime result PASS không được auditor chấp nhận. Acceptance hiện từ chối trường hợp này thay vì báo PASS thiếu bằng chứng.

Current regression sau sửa acceptance: **425 pytest PASS**, hai ROS packages build, py_compile và diff-check PASS. Integration của kiểm tra finalization mới chưa chạy lại; chưa có 10/10 trên profile validation cuối. Cần tái sử dụng shutdown hợp tác từ update thread và kiểm định zero-only trước khi mở thêm motion. [Nguyên nhân, bản sửa, tất cả PASS/FAIL và raw evidence](prearm_handoff_latency_remediation.md). Các phần phía dưới giữ lịch sử theo fingerprint; lỗi watchdog/publish/rclpy cũ vẫn UNRESOLVED. Không có benchmark Stage C mới.


## Cập nhật hiện hành — abort và fault recovery đã tái kiểm định

**PASS cho cổng bounded smoke/fault trên fixture đã thử**: 10/10 phiên zero-only độc lập trên cùng fingerprint; 1.149 final commands đều zero; max lease age 165,674 ms < 300 ms; deadline abort tới pose E-stop lớn nhất 33,636 ms. Moving-stop mới PASS 16,161/18,940 ms (Gazebo/odometry). SAC inference timeout dừng 138,507/204,346 ms; PPO mất LiDAR dừng 248,539/329,282 ms; cả hai phục hồi input mà không tự arm/chuyển động lại. Ngưỡng stop 0,85 s và simulation dwell 0,20 s giữ nguyên.

Đã thay client abort khởi chạy muộn bằng native client độc lập chuẩn bị trước arm, ghi actual request boundaries và đợi đủ dữ liệu sau latch. Lần timeout_03 vẫn FAIL; wrapper/validator lỗi và batch domain 233 đều được bảo toàn, không cộng dồn thành PASS. Chi tiết nguyên nhân, giới hạn và regression 412 PASS: [kiểm định independent abort](independent_abort_timing_verification.md). Raw tổng hợp: [current_evidence_audit.json](../evidence/b1b_fault_closure_current_20261208/abort_path_diagnosis/current_evidence_audit.json).

Lỗi watchdog 304,510 ms, publish 318,592 ms và rclpy lịch sử vẫn UNRESOLVED. Kết quả mới đóng blocker cụ thể về E-stop observation và fault recovery trên cấu hình bounded đã thử; chưa chứng minh hoàn tất navigation tới đích hoặc benchmark Stage C. Cấu hình Stage C có tải Nav2/world khác phải được xác minh tương ứng. Các quyết định PASS/FAIL/BLOCKED bên dưới là lịch sử, đọc theo run/fingerprint của chúng.

## Hồ sơ được giữ từ các lượt trước

# B1b SAC timeout-fault verification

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

> **Lưu ý về thứ tự thời gian:** Hồ sơ này giữ lại các lần FAIL và các quyết định trung gian theo đúng lịch sử. Những câu cũ như “B1b chưa đóng” phản ánh trạng thái tại thời điểm ghi đoạn đó. Mục [Kết quả mới nhất và quyết định đóng B1b](#kết-quả-mới-nhất-và-quyết-định-đóng-b1b) ở cuối hồ sơ là quyết định hiện hành: PASS kỹ thuật có giới hạn trên fixture, không phải nghiệm thu điều hướng hay cấp quyền Stage C.


**Quyết định hiện hành:** B1b PASS trong phạm vi chuyển động Gazebo giới hạn. [Kết quả và giới hạn áp dụng](#kết-quả-mới-nhất-và-quyết-định-đóng-b1b).

**B1b chưa đóng do lần kiểm tra pre-arm mới FAIL.** Các bài kiểm định chuyển động ngắn, dừng, lỗi worker và lỗi LiDAR trên cấu hình UDP loopback đã PASS ở các lần nêu dưới đây. Phạm vi kiểm định gồm readiness, quyền publisher, một lần arm mỗi phiên, chuyển động ngắn của SAC/PPO, dừng có mã tương quan, worker không phản hồi và mất dữ liệu LiDAR. Hồ sơ dưới đây tách kết quả kỹ thuật của cấu hình đã thử khỏi việc nghiệm thu hành chính hoặc cấp quyền chạy Stage C.

## Tiêu chí và bằng chứng

| Tiêu chí | Trạng thái | Bằng chứng |
| --- | --- | --- |
| Đồng hồ, epoch, ROS/Gazebo ownership, watchdog, shutdown đủ trace | PASS | [10 phiên zero-only trên cấu hình loopback](../evidence/native_publish_wait_probe/loopback_qualification_02/qualification_summary.json). Preflight mới khớp fingerprint của harness fault, arm epoch 0, tuổi lệnh lớn nhất 138,616 ms và zero-only. |
| Phép thử xung có chuyển động và dừng | PASS | [Chuỗi chuyển động loopback](loopback_motion_acceptance.md). Dừng theo pose Gazebo 19,0 ms và odometry 34,9 ms. |
| SAC trong cửa sổ không quá 0,8 giây | PASS | 0,780713 giây. Dừng 17,4/27,6 ms; khoảng cách 0,800000 → 0,793557 m; checkpoint xác minh SHA-256. |
| PPO trong cửa sổ không quá 0,8 giây | PASS | 0,781063 giây. Dừng 5,5/22,9 ms; khoảng cách 0,800000 → 0,793617 m; checkpoint xác minh SHA-256. |
| Dừng khẩn cấp khi policy đang hoạt động | PASS | Có yêu cầu stop tương quan, lệnh cuối zero và pose đứng yên trước teardown trong cả hai bài policy. Ngưỡng 0,85 giây giữ nguyên. |
| SAC worker không phản hồi khi có chuyển động | PASS | Dừng theo `stale_command`. Xem số liệu fault bên dưới. |
| PPO mất dữ liệu LiDAR khi có chuyển động | PASS | Dừng theo `stale_feedback`. Xem số liệu fault bên dưới. |
| Điều hướng tới đích, mở rộng thời lượng và bài đo va chạm | NOT RUN | Bài ngắn chỉ kiểm tra tiến về đích và dừng. Cần contract điều hướng thời lượng dài hơn và tiêu chí đích/va chạm được chốt. B48 mở rộng và benchmark không thực hiện trong phạm vi này. |
| Nguyên nhân riêng của watchdog 304,510 ms và publish 318,592 ms lịch sử | UNRESOLVED | Giữ traces cũ. Đã tái hiện một hiện tượng chờ mutex Fast DDS cùng lớp lỗi và kiểm định biện pháp loại đường truyền SHM ở supervisor. Không quy kết nguyên nhân cho từng lần lịch sử khi thiếu dữ liệu phù hợp. |
| Nghiệm thu chính thức và công bố benchmark | NOT RUN | Chưa có checklist có nguồn và quyền duyệt tương ứng. Không dùng kết quả smoke để suy ra tỷ lệ tới đích hoặc va chạm. |

## Kiểm tra lỗi trên cấu hình loopback

Mỗi phép thử dùng checkpoint gốc đã xác minh và profile DDS đúng fingerprint. Bài thử đã thấy chuyển động, sau đó gửi đúng một `SIGSTOP` qua pidfd tới worker SAC hoặc bridge LiDAR PPO đã kiểm tra PID, thời điểm bắt đầu và nhận dạng. Không dừng bridge lệnh hoặc supervisor. Đầu ra được đưa về zero theo cơ chế freshness. Tiến trình bị treo chỉ được tiếp tục sau khi downstream stop đã latch để đóng phiên. Hệ thống vẫn dùng abort độc lập qua Gazebo, watchdog 300 ms và tiêu chí dừng 0,85 giây.

| Phép thử | Arm đến lỗi (ms) | Dừng Gazebo / odometry sau lỗi (ms) | Tuổi lệnh watchdog lớn nhất (ms) | Abort dự phòng latch sau lỗi (ms) |
| --- | ---: | ---: | ---: | ---: |
| SAC worker treo | 418,2 | 165,7 / 173,5 | 137,656 | 1059,0 |
| PPO gián đoạn LiDAR | 286,7 | 97,3 / 115,0 | 117,805 | 1150,7 |

Cả hai phiên xác minh supervisor quyết định zero do đúng lý do, có zero thật trên ROS, Gazebo pose và odometry cùng đứng yên trước khi abort dự phòng latch, không expiry hoặc re-arm, đầy đủ trace mỗi tiến trình và Gazebo thoát sạch. Mốc dừng là onset của trạng thái đứng yên được xác nhận bằng cửa sổ duy trì 0,20 giây mô phỏng. Bằng chứng gốc ở [ai/evidence/b1b_fault_closure](../evidence/b1b_fault_closure/).

**Giới hạn cần chuyển sang pilot Stage C:** tiến trình abort được tạo trước arm và hẹn *khởi chạy lệnh* sau 0,90 giây. Latch đo được khoảng 1,477 giây sau arm ở SAC và 1,437 giây ở PPO, gồm khởi chạy và discovery của CLI. 0,90 giây không phải giới hạn đảm bảo cho latch. Các bài này PASS bởi cơ chế freshness chủ động dừng trước fallback. Trước pilot kéo dài cần đặt và đo tiêu chí abort theo thời điểm latch thực tế, không theo mốc bắt đầu CLI.

Lần SAC thất bại vì trộn trace được giữ riêng, bản chạy lại đạt đầy đủ. Các thất bại lịch sử vẫn giữ nguyên. Không suy ra hoàn tất điều hướng hoặc chạy Stage C chỉ từ hồ sơ này.

[Checklist Stage C-SIM](stage_c_checklist.md)

## Kiểm tra mở rộng sau khi khôi phục tiến trình

**FAIL ở lần chạy với kiểm tra khôi phục, trước arm.** Preflight mới của harness đạt. Khi worker SAC khởi động trong lượt kế tiếp, watchdog ghi `watchdog_expired` ở tuổi lệnh 300,092 ms. Harness từ chối arm, tất cả lệnh cuối đều zero và không gửi SIGSTOP. Kiểm tra khôi phục thực tế và phiên PPO tương ứng là NOT RUN. Hai phép thử fault ở bảng trên vẫn PASS trong các lần đã chạy; kết quả đó không xóa failure sau này.

Các trace cùng boot, cùng `CLOCK_MONOTONIC`. Trong khoảng trống callback bridge 315,653 ms, supervisor hoàn tất 6 lần publish, mỗi lần không quá 0,371 ms theo dữ liệu trong khoảng đó. Đồng hồ Gazebo tiếp tục tiến. Thread bridge chỉ tích lũy 0,273 ms CPU giữa lần callback trước kết thúc và lần callback sau bắt đầu. Callback tiếp theo ở 14,961 ms sau expiry. Chưa đủ dữ liệu để phân biệt DDS không giao với executor bị giữ hoặc chờ trong thư viện. Sự kiện khác với lần quan sát `publish()` của supervisor bị chặn trong Fast DDS. Xem [timeline thô đối chiếu](../evidence/b1b_fault_closure/with_recovery/timeout/causal_timeline.json).

**Quyết định mới nhất: B1b chưa đóng.** Giữ PASS cho chuỗi ngắn và các bài fault đã đạt. Giữ FAIL cho lần pre-arm mới. Công việc offline Stage C vẫn làm được, pilot có chuyển động chưa đủ điều kiện qua cổng B1b.

Chẩn đoán follow-up không arm không bắt được stack trong khoảng trống đang hoạt động. Watchdog có expiry 300.682 ms lúc teardown, 311.072 ms sau khi bắt đầu dừng supervisor. Đây là sự kiện riêng với lỗi pre-arm. Xem `bridge_worker_start_no_arm/`.

Hồi quy cuối: 210 pytest PASS, hai ROS package build PASS, py_compile PASS và git diff --check PASS. Git: `feat/gazebo-policy-adapter` ở `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`. Xem `final_status.json` để đối chiếu đúng danh sách.

Đã gửi lỗi mới và checklist tới cuộc chat dự án. Rà soát đồng ý giữ cổng đóng và khoanh phép thử lần sau ở bridge: cần tách DDS arrival/take, lịch executor, callback entry/exit và Gazebo forward trong một phiên không arm. Ý kiến này không thay thế trace hoặc quyết định nghiệm thu.

## Kết quả mới nhất và quyết định đóng B1b

**PASS cho phạm vi B1b được phép trên fixture Gazebo cô lập.** Trên cùng fingerprint cuối, **10/10** zero-only PASS, trạng thái watchdog tại arm cũ nhất **13,182 ms** và tuổi lease lớn nhất **148,853 ms** so với giới hạn **300 ms**. SAC và PPO khởi động riêng khi không arm, mỗi worker phát 17 candidate và tất cả lệnh cuối đều zero. [Tổng hợp có fingerprint, SHA-256 checkpoint và từng kết quả](../evidence/b1b_command_bridge_isolation/completion_summary.json)

| Bài thử trên cấu hình cuối | Kết quả | Dừng theo pose Gazebo / odometry | Quan sát |
| --- | --- | --- | --- |
| Arc giới hạn | PASS | 17,8 / 37,0 ms | Dịch chuyển thực, dừng khẩn tương quan |
| SAC | PASS | 18,2 / 54,9 ms | 0,781 s active, khoảng cách đích 0,8000 → 0,7959 m |
| PPO | PASS | 18,7 / 39,8 ms | 0,782 s active, khoảng cách đích 0,8000 → 0,7939 m |
| Worker SAC treo rồi tiếp tục | PASS | 257,1 / 265,6 ms | Dừng do `stale_command`, 27 lệnh cuối zero sau resume, dịch chuyển và góc dư quan sát bằng 0 |
| Mất LiDAR PPO rồi khôi phục | PASS | 254,3 / 264,2 ms | Dừng do `stale_feedback`, 27 lệnh cuối zero sau resume, dịch chuyển và góc dư quan sát bằng 0 |

Tất cả bài dừng dùng chuẩn **0,85 s** và cửa sổ xác nhận đứng yên theo mô phỏng **0,20 s**. Hai bài lỗi dừng nhờ cơ chế freshness trước khi abort độc lập latch. Fallback latch đến sau lỗi **1,035 s** và **1,061 s** trong hai bài này. Đây là thời gian thực đo được của dự phòng trong các phiên cụ thể. Pilot dài hơn cần contract riêng cho độ trễ của fallback. Bằng chứng gồm raw stop events, ROS candidate/lệnh áp dụng, LiDAR, odometry, pose Gazebo và process lifecycle. [Hồ sơ arc, SAC, PPO và fault recovery](../evidence/b1b_command_bridge_isolation/startup_logging_motion/)

- **PASS hồi quy cuối.** 215 pytest, build cả hai gói ROS, `py_compile`, kiểm tra xacro 20/10 Hz và `git diff --check` đều exit 0. Còn một cảnh báo Axes3D từ bài render 2D. [Log và mã thoát](../evidence/b1b_command_bridge_isolation/regression_final_review/)
- **FAIL lịch sử được giữ nguyên.** Bao gồm watchdog hết hạn 304,510 ms, 300,092 ms, 300,580 ms và 302,002 ms, lỗi clock, lỗi khởi tạo worker và lần PPO quan sát lệnh ROS còn trong hàng đợi sau zero tại nguồn. Những lượt này không được tính vào chuỗi PASS cuối. [Phân tích timeline và thay đổi](command_bridge_isolation_verification.md)
- **UNRESOLVED.** Nguyên nhân chính xác của lần 304,510 ms, publish 318,592 ms và rclpy subscription RuntimeError vì thiếu trace tương ứng. Nguyên nhân timing cụ thể bên trong logger của lần timer đầu cũng chưa được phân rã. Kết quả hiện tại đủ cho closure kỹ thuật có giới hạn của fixture đã kiểm chứng.
- **NOT RUN.** Điều hướng tới đích, pilot thời lượng dài hơn, benchmark, đo contact/collision cho benchmark và kiểm chứng trên phần cứng. PPO và SAC trong thử nghiệm hiện tại đều chưa tới đích.
- **BLOCKED theo phạm vi phê duyệt.** Motion Stage C-SIM chờ đặc tả, tiêu chí pilot và quyền chạy chính thức. Chuẩn bị offline có thể bắt đầu. [Checklist Stage C-SIM](stage_c_checklist.md)

Git vẫn ở `feat/gazebo-policy-adapter`, HEAD `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`. Hồ sơ và thay đổi được giữ cục bộ. [Git status](../evidence/b1b_command_bridge_isolation/final_git_status.txt) · [Diff stat](../evidence/b1b_command_bridge_isolation/final_git_diff_stat.txt)



## Addendum — Stage C entry evidence, 2026-12-07

The earlier PASS table is retained as historical evidence for its isolated fixture fingerprint and bounded test scope. It is not a universal clearance for the current Stage C runtime. The current D3D12 Stage C qualification measured direct Gazebo /lidar source scan gaps up to 393 ms against the unchanged 300 ms freshness limit; the 40 Hz and 2 ms physics candidates triggered simulator_stalled. A zero-only run also failed on stale scan. No policy goal-navigation benchmark was run. Current Stage C motion gate is BLOCKED pending a verified simulator/sensor-cadence fix. See stage_c_execution_status.md. These later failures do not erase the earlier fixture passes or establish the cause of the historical 304.510 ms command lease expiry.


## Addendum — current bounded SAC requalification (2026-12-08)

A later isolated check confirmed the native arm-client correction under the current recorded setup. Positive/negative arcs and a single SAC window of 0.500 s passed actual motion and stop checks. SAC generated current-epoch commands that the supervisor forwarded, produced 0.733 mm Gazebo displacement and +0.003315 rad yaw, and stopped in 8.823 ms (Gazebo) / 145.215 ms (odometry). It did not reach its goal; the final distance was slightly greater than the initial distance. This supports only a bounded motion/stop PASS, not navigation success or Stage C authorization. The previous CLI-delay run remains FAIL, the malformed 62-character hash attempt remains a preserved preflight rejection, and historical watchdog/publish/rclpy failures remain unresolved. Full evidence: [bounded policy-motion requalification](b1b_bounded_policy_motion_qualification_2026-12-08.md).


## Cập nhật mới nhất — PPO 0,8 s và harness hậu dừng (2026-12-08)

Một lượt PPO bounded 0,8 s trên fingerprint hiện hành được ghi **FAIL** vì assertion cũ đòi wheel target Gazebo zero ngay sau terminal trigger. Raw trace có một mẫu target nonzero tại +3,415 ms source time; supervisor phát hiện stop ở +4,878 ms, zero publish return +5,079 ms, watchdog receive +5,725 ms, và target zero ở +23,423 ms. Re-analysis offline bằng verify_stopping() hiện hữu xác nhận Gazebo/odometry dừng lần lượt trong 23,423/19,319 ms, không nonzero final command sau deadline, và không tái kích hoạt. Assertion harness đã được sửa để dùng giới hạn stop gốc 0,85 s và kiểm tra latch không tái kích hoạt. **Không chạy lại chuyển động** trong lượt này. Vì vậy không relabel run gốc: PPO 0,8 s tích hợp sau sửa là **NOT RUN**, completion gate tương ứng **BLOCKED/NOT REVERIFIED**. Các lượt SAC/PPO bounded trước đó và các lỗi lịch sử được giữ nguyên; nguyên nhân watchdog 304,510 ms, publish 318,592 ms và rclpy._take_subscription vẫn **UNRESOLVED**. Chi tiết và trace: [focused report](b1b_ppo_bounded_stop_harness_correction_2026-12-08.md), [offline JSON](../evidence/estop_probe_diagnosis_20261208_01/native_arm_ppo_bounded_08s_01/offline_stop_reanalysis.json).
