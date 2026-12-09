> **Trạng thái cập nhật 2026-12-08:** B1b bounded safety đã có bằng chứng PASS; PPO/SAC pilot 5/15/45 giây ở 0,07 m/s, ±0,15 rad/s đều chuyển động hướng goal và dừng an toàn, chưa tới goal. Episode SAC dài hơn FAIL `scan_stale` khi armed; dừng mở rộng motion. Đã tái hiện và sửa riêng race timestamp trong observer, zero-only 120 s sau sửa PASS. Đang kiểm chứng no-motion cấu hình vật lý 2 ms để cải thiện headroom sensor. Stage C chưa hoàn thành, held-out benchmark chưa chạy. Các trạng thái ngày 2026-12-07 bên dưới là lịch sử. Xem [pilot hiện hành](navigation_policy_pilot_results.md), [race observer](observer_freshness_race_analysis.md) và [snapshot v4](stage_c_runtime_freeze.md).

# Stage C-SIM — trạng thái thực hiện và quyết định hiện tại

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

## Hồ sơ trước lần cập nhật này


**Cập nhật:** 2026-12-07
**Kết luận:** Stage C chưa hoàn thành. Chuẩn bị protocol và bộ scenario offline đã tiến triển; benchmark điều hướng vẫn BLOCKED bởi readiness/sensor freshness trong cấu hình Gazebo hiện tại. Không chạy PPO/SAC/Nav2 goal navigation hay benchmark trong lượt cập nhật này.

## Quy mô benchmark đã chốt

Protocol làm việc do người dùng yêu cầu dùng:

- **300 test scenario held-out:** 100 open, 100 indoor, 100 narrow.
- **90 validation scenario:** 30 mỗi nhóm; chỉ dùng để phát triển/tuning và không đưa vào metric test.
- Cùng test scenario IDs cho Nav2, PPO và SAC.
- Đánh giá trước một checkpoint PPO và một checkpoint SAC hiện có; deterministic inference; ghi SHA-256.
- Baseline đánh giá một lần mỗi scenario/phương pháp. So sánh thuật toán rộng hơn cần 5 training seed/thuật toán; đây là follow-up tùy chọn, không phải lý do để train ngay.
- Goal 0.25 m; giữ trong goal 1.0 simulation s với vận tốc theo ngưỡng hiện hữu; timeout 120 simulation s.
- Giữ nguyên watchdog 300 ms và stop acceptance 0.85 s. Wall time và simulation time được báo riêng.

300 là workload cân bằng cho capstone, không phải số mẫu chuẩn chung. Ở p gần 0.8, Wilson interval hai phía 95% cho 300 episode độc lập có nửa độ rộng khoảng 4.5 điểm phần trăm; mỗi nhóm n=100 khoảng 7.8 điểm. Các episode ở đây lồng trong world/layout nên không được diễn giải các khoảng đó như bảo đảm độc lập. So sánh sẽ resample theo world_sha256 và phân tầng theo nhóm; chỉ có 10 test worlds/category nên kết luận subgroup/generalization vẫn có giới hạn.

Tài liệu nghiên cứu tham khảo đánh giá mobile robot có thiết kế 5 training seed × 10 evaluation trials/condition trên bốn Gazebo worlds, nhưng không đề xuất một N phổ quát; ROSNavBench cũng nhấn mạnh lặp thử và nhiều metric mà không đặt một sample count chuẩn. RLiable yêu cầu báo interval estimates, score distributions và phương pháp bootstrap trong deep RL. Vì vậy 300 test scenario là lựa chọn ngân sách hợp lý cho Aplus, không phải một “chuẩn ngành” hay bằng chứng đủ cho mọi claim:
- [A Learning Framework for Robust Navigation of Mobile Robots Under Partial Observability, Robotics 2026](https://www.mdpi.com/2218-6581/15/7/125)
- [ROSNavBench, Robotics 2026](https://www.mdpi.com/2218-6581/15/10/186)
- [Deep Reinforcement Learning at the Edge of the Statistical Precipice, NeurIPS 2021](https://arxiv.org/abs/2108.13264)
- [How Many Random Seeds? Statistical Power Analysis in Deep RL](https://arxiv.org/abs/1806.08295)

Acceptance specification chính thức của capstone vẫn chưa được xác minh. Mục tiêu roadmap SR 80% được xem là điểm ước lượng cần báo cùng CI, không phải yêu cầu lower-bound 95% ≥80%.

## Chất lượng manifest

QA trước mọi episode/tuning phát hiện manifest cũ có 24 world geometries duy nhất cho 30 test layouts: open 10/10, indoor 8/10, narrow 6/10. Không có test episode hoặc validation tuning nào đã chạy trên manifest cũ. Thay đổi này là kiểm tra diversity tĩnh, không chọn scenario theo hiệu quả policy.

Generator hiện từ chối layout trùng hash trong từng split/category và ghi world paths có thể phân giải. Manifest v3 hiện là bản đóng băng; v1 bị thay do trùng geometry, v2 bị thay vì world paths không phân giải từ package-share. Không có tuning/episode trên các bản bị thay:

- [Manifest v3](../configs/stage_c/scenario_manifest.unique_v3.yaml)
- [Protocol và SHA-256](../configs/stage_c/experiment_protocol.yaml)
- [Freeze receipt v3](../evidence/stage_c_finalization_20261207_01/freeze_receipt_v3.json)
- [QA manifest v3, map hashes và route feasibility](../evidence/stage_c_finalization_20261207_01/scenario_manifest_unique_v3_validation.json)
- [Gazebo SDF validation v3](../evidence/stage_c_finalization_20261207_01/sdf_validation_v3.json), [installed package path check](../evidence/stage_c_finalization_20261207_01/installed_package_path_validation_v3.json), [freeze integrity](../evidence/stage_c_finalization_20261207_01/frozen_manifest_integrity_v3.json)

Kết quả QA đã ghi nhận: 300 test + 90 validation, 30/30 test world hashes duy nhất (10/category), 9/9 validation hashes duy nhất (3/category), scenario IDs/seeds duy nhất, mọi map/world hash và route reference kiểm tra được, 39/39 SDF parse PASS, 39/39 world/map paths phân giải đúng từ package đã build. Held-out motion/tuning runs: 0. Các manifest cũ và evidence của chúng được giữ nguyên, không bị ghi đè.

## Safety gate và kết quả mô phỏng mới nhất

B1b trước đây có PASS giới hạn trên fixture cô lập, gồm các stop/policy smoke tests được ghi trong [completion review](b1b_completion_review.md). PASS đó không tự mở Stage C.

Trên cấu hình hiện dùng để chuẩn bị Stage C, nguồn Gazebo /lidar chạy theo simulation time 20 Hz nhưng scan source wall gaps đo được median 271 ms, max 393 ms; ROS-to-Gazebo scan bridge lag đo được tối đa 2.232 ms. Vì thế dữ liệu có lúc vượt giới hạn freshness 300 ms ngay tại nguồn Gazebo. Cấu hình 40 Hz và candidate physics step 2 ms đều gặp simulator_stalled; không được dùng như cách nới watchdog hay tiếp tục chuyển động:
- [20 Hz direct-source trace](../evidence/stage_c_d3d12_zero_sensor_trace_20261207_01)
- [40 Hz candidate failure](../evidence/stage_c_d3d12_zero_lidar40_20261207_01)
- [2 ms physics candidate failure](../evidence/stage_c_d3d12_zero_physics2ms_20261207_01)
- [Zero-only stale-scan run](../evidence/stage_c_d3d12_zero_prearm_20261207_04)
- [Motion-stop observation failure, no goal navigation](../evidence/stage_c_d3d12_motion_stop_20261207_06)

Lần stop-test có displacement millimeters-level nhưng verifier chưa lấy đủ 0.20 simulation-second stopped-state dwell trước khi kết thúc quan sát. Đây là bằng chứng không đầy đủ, không phải PASS dừng; runner đã được sửa để chờ thêm bằng wall time nhưng chưa có lần xác minh PASS sau thay đổi. Không có PPO/SAC goal navigation hoặc benchmark result mới. Stage C motion gate vì vậy **BLOCKED**. Không phát sinh nonzero command trong các zero-only run; stop test trên fixture là phép thử chuyển động giới hạn trước đó và không phải episode điều hướng.

## Trạng thái theo work package

| Work package | Trạng thái | Bằng chứng / giới hạn |
|---|---|---|
| C0 Protocol, metrics và scenario offline | **PARTIAL PASS** | Protocol số liệu đã chốt; v3 manifest QA PASS; paired world-cluster bootstrap helper và unit tests PASS trong regression. Checkpoint hashes, full evidence pipeline e2e, official spec/approver còn thiếu. |
| B1b / C1 safety entry and closed-loop pilot | **BLOCKED** | Current sensor source freshness/stall gate chưa đạt. Không chạy thêm motion. |
| C2 Nav2 vs PPO vs SAC held-out benchmark | **NOT RUN** | Chờ C1 và từng episode gate. |
| C3 optimization/retraining | **NOT RUN** | Chưa có validation navigation data; không train/tune checkpoint. |
| C4 simulation release assessment | **NOT RUN** | Không có benchmark outcome. |

## Kiểm tra hồi quy offline hiện tại

| Kiểm tra | Kết quả | Bằng chứng |
|---|---|---|
| Full pytest | **PASS — 326 passed**, không loại file test | [Log](../evidence/stage_c_finalization_20261207_01/pytest_final_v3.log) |
| ROS build | **PASS — 2 packages**, 117 file world/map v3 được install | [Log](../evidence/stage_c_finalization_20261207_01/colcon_build_unique_v3.log) |
| Python compileall | **PASS** | [Tổng hợp](../evidence/stage_c_finalization_20261207_01/regression_final_v3.json) |
| git diff --check | **PASS** | [Tổng hợp](../evidence/stage_c_finalization_20261207_01/regression_final_v3.json) |
| Gazebo SDF parse | **PASS — 39/39** | [Kết quả](../evidence/stage_c_finalization_20261207_01/sdf_validation_v3.json) |
| Manifest/protocol hashes | **PASS** | [Integrity check](../evidence/stage_c_finalization_20261207_01/frozen_manifest_integrity_v3.json) |

Regression dùng Ubuntu 24.04.5/WSL2, ROS Jazzy, Gazebo Sim 8.15.0, Python 3.12.3, pytest 9.2.0. Pytest auto-plugin discovery bị tắt trong command; toàn bộ ai/tests vẫn được thu thập và chạy.

Git hiện vẫn ở branch feat/gazebo-policy-adapter, HEAD 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158; working tree dirty và không có commit mới. Không có push/merge/main/Overleaf changes trong lượt này.

## Checklist tiếp theo

1. Truy nguyên và sửa simulator update/LiDAR source cadence để scan age giữ dưới 300 ms mà không nới watchdog, physics safety hay stop limit.
2. Chạy lại no-motion sensor/clock/watchdog qualification trên đúng cấu hình; cần fresh synchronized scan, odom, TF và downstream status.
3. Chạy lại strict zero-only pre-arm qualification; dừng ở failure đầu tiên.
4. Khi các gate đó PASS, chạy lại bounded moving-stop và xác nhận bằng odometry + Gazebo pose trong 0.85 s; chỉ sau đó pilot Nav2/PPO/SAC riêng biệt theo authorization đã có.
5. Lưu checkpoint SHA-256, source/dirty-patch hash, runtime profile và episode manifest; xác nhận SDF/map server/plugin/contact runtime.
6. Chạy pipeline pilot trên validation IDs; kiểm thử reset, termination, collision labeling, infrastructure failures, stop/abort và complete trace.
7. Sau pilot đạt, mới chạy test set đóng băng: 300 IDs × 3 methods = 900 episode cho một Nav2 baseline + một PPO + một SAC checkpoint. Bất kỳ tuning nào chỉ trên 90 validation IDs.
8. Báo tất cả attempted episodes, infrastructure failures, SR/CR/TR, SPL coverage, path/time distributions, safety interventions, cluster-aware uncertainty và limitations.

**Không có workaround Stage C:** nếu source freshness/stall chưa được sửa và xác minh, benchmark điều hướng tiếp tục BLOCKED. Không tuyên bố Stage C hoặc B1b đã hoàn tất, không tuyên bố SR 80% đạt được.
## Addendum — runtime gate, 2026-12-07

Hai strict zero-only run trên build unique_v3 và renderer mặc định PASS, trong đó một run xác nhận independent abort latch bằng watchdog emergency-stop event. Một bounded 0.2 s, 0.02 m/s moving-stop attempt sau đó **FAIL** vì chỉ thấy ba mẫu wheel target nonzero và không thấy odometry motion đủ trước trigger. E-stop được ghi nhận 0.659 s sau trigger, nhưng đây không phải stop acceptance nếu chưa đo chuyển động và settled dwell. Stage C motion vẫn **BLOCKED**; không chạy policy/navigation. Phân tích và bằng chứng: [runtime gate update](stage_c_runtime_gate_update.md).


## Addendum — failure-evidence preservation fix (2026-12-07)

Review of the failed bounded stop showed that result.json recorded 429 odometry callbacks, but odometry_samples.csv and exception_stop_observation.json were absent. The runner gated the exception snapshot on the ROS observer thread still being alive and wrapped the full artifact batch in one broad exception handler that suppressed write errors. The available record does not establish which condition caused the missing files, so the measurement gap remains unexplained.

The runner now attempts the exception snapshot whenever an observer exists, records observer-thread liveness, and writes odometry, final-command and watchdog traces independently with exclusive file creation. An existing file is preserved; each write outcome is returned in the failure result. This is an evidence-capture correction only. It does not change pulse limits, command limits, watchdog behavior, or stopping acceptance.

- Focused failure-evidence tests: **3 PASS**.
- Current full pytest: **329 PASS**.
- compileall: **PASS**.
- Fresh ROS build using system Python: **2 packages PASS** (robot_aplus_description, robot_aplus_simulation).
- git diff --check: **PASS**.
- No Gazebo runtime rerun was made after this code change.

The earlier moving-stop result remains **FAIL**. The run produced three nonzero final-command publish calls (0.005890, 0.012173 and 0.017566 m/s) and three nonzero wheel-target samples. Trigger-to-watchdog emergency-stop was 0.659165 s; trigger-to-independent-abort service completion was 0.762726 s. Gazebo pose changed at most 0.00004562 m from the recorded initial pose, below the runner's pre-stop ground-truth motion condition. The stop verifier also requires odometry velocity at or above 0.005 m/s (or angular velocity at or above 0.015 rad/s) in its 150 ms pre-trigger window. The run therefore supplies no measured deceleration or stopped-state dwell acceptance.

The detailed odometry series for that failed run is unavailable; 429 callback count is not a substitute for recorded values. No additional movement or policy navigation was attempted. B1b/C1 remains **BLOCKED**; PPO, SAC, Nav2 goal navigation and the held-out benchmark remain **NOT RUN**. Historical watchdog expiration 304.510 ms and 318.592 ms publish latency remain **UNRESOLVED**.

Verification commands, exact outcomes and the working-tree snapshot are in [failure-evidence remediation evidence](../evidence/stage_c_failure_evidence_fix_20261207_01/).
## Addendum — runtime isolation recheck (2026-12-07)

A no-motion comparison found 20 Hz sensor delivery near schedule in the static sensor-only profile (100 scans, maximum 59.233 ms wall gap) and in the robot-plus-bridge profile (116 matched ROS/Gazebo scans, maximum 104.150 ms; clock gap maximum 224.542 ms). These measurements do not establish the safety gate: the sensor-only profile had a 554.703 ms maximum clock-observer gap and no watchdog, while the robot/bridge profile had no supervisor.

A real supervisor disarmed profile produced only zero final commands and no odometry motion. Its verification result remains INCOMPLETE because the harness counted its own /cmd_vel observer subscription against an expectation of one subscriber. The same publisher GID later resolved to command_safety_supervisor metadata for 11.554 seconds, but the probe did not associate that endpoint with a saved process identity and did not arm. A startup clock gap of about 446 ms occurred between 2 ms and 3 ms simulation timestamps before any arm request; its cause is not identified.

The comparisons do not explain the historical 304.510 ms watchdog expiration or 318.592 ms publish interval. Software rendering alone is not sufficient to explain all earlier gaps, but navigation-load contention and startup scheduling remain unproven hypotheses. No project source or safety threshold was changed. Current full pytest (344 passing progress markers, exit 0), isolated two-package ROS build, compileall, and git diff --check passed; exact logs and status are under [runtime recheck evidence](../evidence/focused_gate_recheck_20261207_02/). Stage C motion remains BLOCKED.

<!-- STAGE_C_C4_ASSESSMENT_2026_12_09 -->


## Addendum — 2026-12-09, C2/C3/C4

Regression trên working tree hiện tại kết thúc với 751 pytest pass, hai ROS packages build pass, compileall và diff-check pass. Plan v9 policy evidence: PPO 72.573 sim s / 4.768755 m / SPL 0.914285; SAC 74.670 sim s / 4.979496 m / SPL 0.875591. Đây chỉ là hai lượt trên cùng open scenario, không phải success-rate estimate.

Nav2 entry safety-aborted vì source stamp của zero command cũ 316 ms; supervisor latched emergency stop. Không chứng minh stop latency trong 0.85 s; cleanup return code -11 chưa chẩn đoán. Không có episode tiếp theo sau failure. C2 benchmark chưa hoàn tất, C3 optimization chưa chạy, C4 release decision là **NO-GO**. Chi tiết và hashes ở [C3](stage_c_c3_partial_analysis_2026-12-09.md) / [C4](stage_c_c4_release_assessment_2026-12-09.md).
