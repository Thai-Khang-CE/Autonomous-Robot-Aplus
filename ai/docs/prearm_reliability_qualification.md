# Kết quả qualification startup và pre-arm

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


**FAIL và Gate 1 BLOCKED.** Đã thử một lượt độc lập sau sửa lỗi freshness, strict_1, và dừng tại failure đầu tiên. Kết quả 0/1 PASS, 1/1 FAIL. Lượt 2–10 NOT RUN.

## Timeline failure mới

Cùng boot ea28c212-0d30-44cc-b9fd-3ed571f00fdf. Watchdog PID 719, bridge PID 721, supervisor PID 863. Expiration ở monotonic 1514,116673479 s với command age 300,506 ms, sim 1,583 s, epoch 0. Lần refresh cuối ở 1513,816143472 s. Watchdog vẫn zero và arm chưa từng được chấp nhận.

Supervisor publish sequence 5 được gọi ở 1513,859777403 s và trả về ở 1514,178369309 s. Thời gian bên trong lời gọi publish là 318,592 ms. Giữa hai publish-return có khoảng 367,364 ms. Bridge callback interval bao quanh expiration là 365,655 ms và Gazebo Publish-return interval là 365,096 ms. Timer interval tương ứng 320,810 ms. Đây là khoảng hở trực tiếp quan sát được ở phía supervisor publish và bridge, xảy ra trước watchdog timeout. Không đủ scheduler/native-stack trace để phân biệt publish implementation blocking với process descheduling. Không có message ID xuyên Twist để gán chính xác sequence 5 cho một message ở bridge.

478 bridge callbacks có đủ sáu mốc liên tục và tất cả Gazebo Publish trả true. Watchdog local event sequence không gap. 478 supervisor publish calls đều zero, CSV observer có 6 zero và không nonzero, watchdog status không có wheel_targets_zero=false. Snapshot final owner duy nhất là command_safety_supervisor và candidate owner là probe. Các publisher Gazebo trước arm mỗi nhánh có một owner. Không có xác minh snapshot sau stop vì run fail trước stop event chủ động.

Yêu cầu arm duy nhất xảy ra sau expiration, rejected. Gazebo cleanup bị launch nâng từ SIGINT lên SIGTERM sau 5 giây, giữ toàn bộ launch.log. Không tính cleanup là PASS lifecycle. Fail này xảy ra trong cửa sổ pre-arm. Không phải expiration sau explicit stop dự kiến.

## Verification

| Hạng mục | Kết quả |
|---|---|
| Stale source status test trước sửa | FAIL được tái hiện trong before_fix.log |
| Sáu regression cases và toàn bộ pytest sau sửa | PASS, 155 tests, một matplotlib warning |
| Hai package ROS build | PASS, exit 0 |
| py_compile và git diff --check | PASS, exit 0 |
| Zero-only pre-arm strict_1 | FAIL, expired age 300,506 ms và arm rejected |
| Fail-closed command values | PASS trên các trace đã ghi, mọi command zero |
| Valid explicit arm trên bản sửa ở Gazebo | NOT RUN tới trạng thái thành công |
| Reset/re-arm end-to-end trên bản sửa | NOT RUN |
| Lượt qualification 2–10 | NOT RUN sau failure đầu |
| Gate 1 và độ tin cậy 10/10 | BLOCKED |
| SAC/PPO motion, training, benchmark | NOT RUN |

Lệnh tái lập ở ai/evidence/startup_readiness/qualify.sh và regression.sh. qualifier đã chạy strict_1 domain 79, GZ_PARTITION robot_aplus_qualification_bridge_strict_1 với bridge overlay. before_fix.log, outcomes, failure_analysis.txt, strict_1/ và regression.exit giữ bằng chứng. Chỉ dùng regression mới 155 PASS cho checkout hiện tại. Kết quả baseline cũ 149 PASS vẫn được bảo toàn.

## Historical evidence

instrumentation_zero_4 có 93 publish hoàn tất trước stop, 93 receive/refresh và 306 publish sau stop. Watchdog return trước trace sau khi latch giải thích boundary số đếm. policy_checked_10 với age 304,510 ms giữ nguyên FAIL và root cause UNRESOLVED. Failure mới quan sát được publication gap nhưng chưa chứng minh cùng nguyên nhân với failure cũ.

## Gate decision

Giữ Gate 1 BLOCKED. Source-status freshness đã được sửa theo test, còn độ tin cậy runtime không đạt. Không có thêm sửa lỗi scheduling hoặc retry theo suy đoán. Không tạo local commit vì verification runtime chưa đạt. HEAD 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158 trên feat/gazebo-policy-adapter, working tree còn các thay đổi trước và hiện tại. Xem git-status.txt và git-diff-stat.txt trong evidence startup_readiness.

## Chu kỳ chẩn đoán CPU và wall time

Xem runtime_latency_analysis.md cùng ai/evidence/runtime_latency. Đã sửa cách diễn đạt về bridge trong failure startup cũ. 365,655 ms là khoảng giữa callback entry, callback kế tiếp chỉ 0,111 ms. Chu kỳ mới có hai fixture instrumentation và một strict zero-only PASS, explicit arm accepted với status nguồn mới khoảng 23,464 ms. Max lease age strict 206,277 ms. 155 pytest và hai build ROS PASS trên code hiện tại. Nguyên nhân runtime cũ và historical expiration 304,510 ms vẫn UNRESOLVED. Gate 1 BLOCKED cho chuyển động và chuỗi 10-run riêng NOT RUN. Chưa có correction runtime nào được áp dụng.

## Chẩn đoán scheduling cuối cùng

Xem focused_scheduling_diagnosis.md và ai/evidence/scheduling_diagnosis. Một strict zero-only FAIL tại owner snapshot vì node name unknown, trước arm. Đã dừng, không retry. Watchdog expired sau abort/cleanup, khoảng 301,222 ms sau publish-return cuối, mục tiêu bánh xe vẫn zero. Không quan sát publication latency lớn trong run này. Scheduler trace filter local PID không tương ứng kernel TID trong WSL; namespace probe xác nhận local PID 519 so với kernel PID 14527. Do đó không phân biệt được scheduler wait, middleware blocking hoặc GIL với trace thu được. Root cause cũ vẫn UNRESOLVED. Reset/re-arm NOT RUN sau gate failure. 155 pytest, hai ROS build, py_compile và diff check PASS hiện tại. Gate 1 BLOCKED.

## Owner/PID focused verification

Xem command_owner_identity_analysis.md, pid_namespace_trace_verification.md và owner_prearm_acceptance.md. Unknown metadata được tái hiện 73,440 ms trong fixture, cùng native GID. Gate mới giữ fail-closed và yêu cầu GID/process lifecycle/name ổn định. Controlled TID mapping PASS. Strict integrated FAIL trước publisher vì diagnostic marker PermissionError, đã gỡ marker khỏi constructor và dừng. 157 pytest, hai ROS build và syntax/diff checks PASS trên code cuối. Gate 1 BLOCKED; historical latency UNRESOLVED; qualification 10 lượt NOT RUN.

## Qualification zero-only 10 lượt đã khởi động

Run_01 harness PASS và armed zero-only window 1 s an toàn trong raw logs, nhưng acceptance BLOCKED do thiếu watchdog trace drop summary và clean Gazebo exit evidence. Validator initial post-arm classification được sửa theo source contract và giữ raw FAIL cũ. Validation mới vẫn FAIL completeness. Run_02–10 NOT RUN. Xem prearm_10_run_qualification.md, prearm_qualification_decision.md và ai/evidence/prearm_qualification. Historical latency vẫn UNRESOLVED. 157 pytest và hai ROS build PASS hiện tại.


## Attempt mới sau evidence-finalization instrumentation

Xem evidence_finalization_verification.md và ai/evidence/prearm_qualification_finalized. Fixture finalization riêng PASS; attempt mới freeze trước chạy có run_01 PASS, run_02 FAIL acceptance/lifecycle, run_03–10 NOT RUN. Run_02 đã arm zero-only một lần, lease max 140,857 ms, 438 publish calls/returns zero, không ghi expiry; tuy nhiên launch wrapper thoát 2 và Gazebo vẫn sống, thiếu watchdog summary. Chuỗi dừng, không retry. Gate 1 BLOCKED, chưa có 10/10 PASS.

Đã lưu original launch/server logs và process identities, thu dọn riêng Gazebo orphan của run_02. Lỗi helper chỉ chờ leader được xác nhận và sửa offline để chờ cả active group; forced termination vẫn là FAIL clean-exit contract. Test process con sống sau cha exit PASS. Current regression 161 pytest PASS, hai ROS builds, py_compile/diff check PASS; ai/evidence/cleanup_group_recovery chứa lệnh và exit. Sửa này chưa chạy lại integration; không relabel run_02 và không ghép attempt cũ. Historical 304,510/318,592 ms vẫn UNRESOLVED; nguyên nhân Gazebo shutdown chưa xác định. Không commit, push/merge hay motion.


## Probe runtime không lệnh sau yêu cầu tiếp tục

Xem shutdown_runtime_verification.md và ai/evidence/shutdown_runtime_diagnosis. Hai probe không supervisor/arm/velocity publisher xác minh Gazebo/watchdog shutdown và group cleanup. Public launch events ở probe 02 đồng thời ghi robot_state_publisher exit -2 sau teardown. Harness summary PASS không đủ strict clean-exit acceptance: independent review ghi FAIL và dừng thêm Gazebo. Không có pre-arm watchdog fault hoặc nonzero commands. Gate 1 BLOCKED, qualification mới và motion NOT RUN. 161 pytest, hai ROS builds, py_compile và diff check PASS trong lượt mới. Historical latency và Gazebo hang/code2 vẫn UNRESOLVED; không sửa production code hoặc historical evidence trong lượt này.


## Bản sửa single shutdown owner được xác minh

Xem shutdown_owner_verification.md và ai/evidence/rsp_signal_diagnosis. Native actual RSP chứng minh group SIGINT tạo ba đường delivery (harness, timeout, ROS CLI), trong khi leader chỉ có một. Đã sửa harness để pidfd_send_signal đến verified CLI child, giữ GNU timeout/group fallback và mọi safety limits. 168 pytest, hai ROS builds, native single-delivery proof và independent fallback PASS. Một strict zero-only integration trên cấu hình thật PASS, lease age lớn nhất tại receive 128,815 ms; all commands zero, correlated stop, trace drop0 và all child clean exit. Lỗi cấu hình prefix ban đầu được giữ riêng, rejected trước ROS/Gazebo; không có runtime retry. Historical failures vẫn UNRESOLVED. Chưa có qualification 10/10 hoặc motion trên bản sửa ở thời điểm review này.

## Cập nhật: cleanup failure sau SIGINT

Attempt qualification tiếp theo `ai/evidence/prearm_shutdown_owner_qualification` có `run_01 FAIL`; các run 02–10 NOT RUN theo stop-on-first-failure. Supervisor đã explicit-arm zero-only và nhận correlated stop ack trước teardown. Watchdog max receive/lease age 109.191 ms, không ghi expiry; nhưng supervisor thoát 1 và không có `supervisor.jsonl.summary.json`.

Nguyên nhân cụ thể trong log: `KeyboardInterrupt` tại executor spin; final cleanup gọi `_publish(Velocity())` sau `rclpy.ok()` nhưng trước lúc publish, ROS node context invalid; `count_publishers()` phát `RCLError`, khiến đóng input/trace và node bị skip. Sửa offline trong main tránh gọi ROS API ở nhánh KeyboardInterrupt và lồng cleanup bằng `finally`; unexpected errors không bị catch-and-ignore. Bảy fault-injection tests mới PASS. Full regression hiện tại 175 pytest, hai package builds, py_compile và diff-check PASS. ROS/Gazebo chưa chạy lại sau sửa; không tuyên bố đây là post-fix integration PASS.

Gate 1 vẫn BLOCKED; không qualification retry, reset/re-arm, moving-stop hay PPO/SAC. Historical watchdog expiration và publish latency vẫn UNRESOLVED.

## Tích hợp sau bản sửa cleanup supervisor

Một attempt corrected-prefix tách biệt đã chạy run_01 zero-only trên code cleanup mới. Supervisor exit 0 và Python writer hoàn tất đủ 1937 events, dropped=0; vì vậy đường cleanup supervisor sau SIGINT có bằng chứng tích hợp. 472 cặp final publish đều zero; watchdog quan sát 114 receive và 114 refresh, max lease/command age 124.050 ms <300 ms, không ghi expiry; correlated stop được nhận/ack.

Tuy vậy run acceptance **FAIL** do Gazebo server không shutdown sạch: sau SIGINT/SIGTERM, launch không kết thúc trong grace hiện có, harness gửi SIGKILL; launcher return -9 và watchdog plugin không phát summary. Run_02–run_10 NOT RUN. Không thay watchdog 300 ms, emergency stop 0.85 s, hoặc grace/criteria. Preflight qualification chưa đạt 10/10; Gate 1 BLOCKED. Log tại `ai/evidence/postfix_shutdown_qualification_guarded/run_01/`; runner-prefix rejection cũ tại `ai/evidence/postfix_shutdown_qualification/run_01/` được giữ riêng.


## Qualification hiện hành sau parser fix

Một attempt mới, manifest `2e5474ab82cc78b64273291cf81a54b8dbb79b02cbc07c5cebcc6bb77878a8ee`, hoàn tất 10/10 strict zero-only preflight PASS. Lease max 146.845 ms; source watchdog status max age 32.165 ms; min owner metadata stable 100.730 ms. Mỗi run explicit-arm/stop trong current epoch, observation zero-only ≥1 s, final `/cmd_vel` rows zero, valid trace summaries/drop counts và clean Gazebo shutdown. Raw files và outcomes tại `../evidence/prearm_zero_only_qualification_domain_correction_2026-12-06/`.

Batch trung gian có run_03 FAIL do ROS_DOMAIN_ID=233 vượt ngưỡng CycloneDDS và dừng trước arm; giữ nguyên tại `../evidence/prearm_zero_only_qualification_clock_parser_2026-12-06/`. Lượt đó không ghép với batch corrected.

Gate zero-only **PASS**; Stage B1b policy-motion gate chưa đạt: SAC đã emit candidate khác zero nhưng supervisor chỉ xuất zero, không có chuyển động; runtime traceback `rclpy._take_subscription` trên cả supervisor và worker. Không thử lại hay chạy PPO sau failure.


## Cooperative shutdown remediation và qualification hiện hành

Trace take-22100.jsonl ghép được SIGINT với /tf native take trong cùng process/thread và monotonic domain: take bắt đầu 64584142668516 ns, SIGINT tới 64584142741462 ns, RuntimeError xảy ra 64584143354988 ns. Cooperative handler sửa đường shutdown, không suppress RuntimeError. Ba disarmed worker readiness runs sau sửa đều cleanup exit 0, mỗi lượt 8 candidate zero và không có take exception trace mới.

Strict zero-only post-fix: zero_cooperative_01, zero_postfix_02 và zero_postfix_03 PASS đầy đủ arm/zero observation/stop/trace/clean shutdown. zero_postfix_04 pass preflight safety assertions, nhưng Gazebo server không thoát sau SIGINT/SIGTERM trong grace hiện có; launcher bị SIGKILL, return -9 và thiếu watchdog trace summary. Vì completion evidence không đầy đủ, lượt 4 là FAIL/INCOMPLETE cho acceptance và qualification dừng ở 3 lượt PASS sạch; run 5–10 NOT RUN. Không phải watchdog expiry trong armed window và không có nonzero final command.

Root cause SIGINT/take được remediation với mức chắc chắn cao, nhưng cơ chế nội tại chưa có native proof. Nguyên nhân Gazebo shutdown stall chưa xác định. Historical 304,510 ms expiry/318,592 ms publish tiếp tục UNRESOLVED. Policy motion Gate 1 vẫn BLOCKED. Regression cùng code hiện hành: 192 pytest PASS, 2 ROS builds PASS, py_compile và diff check PASS. Chi tiết raw tại ai/evidence/supervisor_candidate_recovery/; không commit/push/merge/main/Overleaf.

## Diagnostic shutdown zero-only — không tính vào qualification

Một diagnostic duy nhất hoàn tất exit 0 ngày 2026-12-06 tại ai/evidence/supervisor_candidate_recovery/zero_shutdown_diag_01/simulation_run_01. Arm tường minh, zero window 1.001607 s, 68 final command rows zero, max watchdog command age 120.766 ms <300 ms, không expiry; correlated stop nhận được và wheel targets zero. Plugin và supervisor summaries đầy đủ; Gazebo thoát sạch trong grace 7 s, không SIGKILL.

Đây KHÔNG phải qualification run và không thay thế bất kỳ historical PASS/FAIL nào. zero_postfix_04 vẫn giữ nguyên. Stall không tái hiện nhưng root cause UNRESOLVED. Gate 1 BLOCKED; qualification mới và PPO/SAC motion NOT RUN.

Hai setup invocation trước được giữ và phân loại SETUP FAILED — PRE-ROS; không tạo ROS/Gazebo processes nên không tính là runs. Xem ai/evidence/supervisor_candidate_recovery/zero_shutdown_diag_01/setup_attempts.md.

## Qualification với teardown qua dịch vụ Gazebo

Batch prearm_native_shutdown_qualification dừng ở lượt 1. Ở quyết định 159, odom là 6,700 s, ROS clock 6,699 s và scan 6,600 s. Output zero. Đã sửa chọn mẫu odom mới nhất có timestamp không vượt clock và có TF đúng thời điểm. Timestamp nhận gốc được giữ để kiểm tra freshness.

Batch prearm_clock_eligible_odometry có 1 PASS và 1 FAIL. Lượt 2 thu được native stack của Gazebo trước SIGKILL. Chi tiết ở gazebo_shutdown_lifecycle_analysis.md. Đã bổ sung yêu cầu server stop sau correlated zero stop, kiểm tra PID và chờ exit trong tổng ngân sách teardown 7 s. Hồi quy 193 passed, một cảnh báo Axes3D. Test fault injection cho thấy khi yêu cầu dừng server lỗi, harness thu dọn child và trả lỗi.

Batch prearm_cooperative_server_stop có 5 PASS, 1 FAIL trước arm, lượt 7–10 NOT RUN. Lượt 6 không đi đến nhánh cooperative teardown sau correlated stop. Trong cùng boot ea28c212-0d30-44cc-b9fd-3ed571f00fdf, seq 54 của supervisor PID/TID 37297 từ 74324.716882760 đến 74325.023936945, tức 307,054 ms elapsed, 0,495 ms thread CPU. Bridge không có callback mới từ 74324.668436241 đến 74325.023208269. Watchdog ghi expiry tại 74324.970258849 và tuổi lệnh 301,136 ms. Hai bản ghi resources.jsonl kết thúc tại 74324.803493761 và 74324.931600513 cho thấy cùng futex_do_wait và cùng schedstat. Snapshot là lấy mẫu tuần tự. Không có native stack của supervisor trong hai mẫu này. Chưa xác định chủ khóa hoặc liên hệ nhân quả với sự cố cũ. Gate 1 BLOCKED. Dữ liệu ở ai/evidence/prearm_cooperative_server_stop/run_06, outcomes.json của batch và regression.log.


## Cập nhật: mutex của trace writer — 2026-12-06

Đã chứng minh một lỗi instrumentation bằng fault injection: Queue.put_nowait vẫn acquire mutex theo cách blocking. Khi thread khác giữ mutex, trace_event không trả về trong 500 ms. Test trước sửa FAIL, hai test khác PASS. Đây là kiểm chứng lỗi logger; chưa phải bằng chứng nguyên nhân của historical watchdog 304.510 ms.

Sửa tối thiểu: producer acquire mutex với blocking=False; nếu bận hoặc queue đầy thì tăng dropped và bỏ bản ghi. Không chờ writer, không ghi file trong producer. Trace thiếu vẫn không đạt evidence completeness. GIL và OS scheduling vẫn có thể làm thread chậm; bản sửa không đưa ra bảo đảm real-time.

Timestamp cũ cmd_vel_publish_call được lấy trước enqueue; khoảng tới publish_return bao gồm enqueue đầu và phần đầu trace cuối. Vì vậy khoảng 318.592 ms/305.030 ms trước đây là khoảng được bao bởi trace, không thể khẳng định toàn bộ ở native ROS publish. Source mới ghi publish_started_ns/publish_finished_ns và CPU-time ngay quanh actual publish, sau trace đầu và trước trace cuối. Bằng chứng cũ được giữ nguyên.

Verification hiện tại: 208 pytest PASS; robot_aplus_description và robot_aplus_simulation build PASS; py_compile và git diff --check PASS, các exit code đều 0. Ba test mới cover mutex contention, full queue và normal event preservation. Runtime zero_run_01 PASS: 485 call/return zero, 116 receive/refresh, max lease age 133.296 ms, no expiration, explicit arm epoch0, validated owner, correlated stop preflight-43425, completed trace dropped=0. Actual publish max 2.029874 ms; call-trace overhead max 0.283729 ms; return-trace overhead max 0.256874 ms. 66 observed final Twist rows đều zero; downstream sau stop báo wheel_targets_zero=true. Không chạy motion.

Observer có một proc read error ở lifecycle tail; raw được giữ, không coi proc samples đầy đủ suốt teardown. Native stack trigger không xảy ra. Chênh lệch giữa các run không đủ chứng minh giảm latency do sửa logger vì không tái hiện stall trong control baseline.

Historical latency cause: UNRESOLVED. B1b overall: BLOCKED, chưa đạt policy-motion acceptance. Chưa chạy 10-run qualification mới sau sửa logger. Các run_02/03 trước sửa và zero_run_01 sau sửa là các phép đo độc lập, không ghép thành qualification. Bước tiếp: kiểm chứng đường candidate trên zero-only fixture và thu direct-publish/native-stack khi stall tái hiện; không suy luận lock owner từ futex hoặc low CPU đơn thuần.

Evidence: ai/evidence/trace_queue_contention/ gồm before_fix.log, after_fix.log, regression.sh, pytest.log, colcon.log, exit_codes.txt, zero_run_01/, analysis_zero_run_01.json, direct_publish_timing.csv, direct_publish_summary.json, source_manifest.json, git-status.txt, git-diff-stat.txt và tracked-changes.patch. Threshold watchdog 300 ms và stop 0.85 s giữ nguyên. Không commit/push/merge hoặc sửa main/Overleaf/checkpoints.


## Qualification sau sửa logger: dừng ở run_08

Attempt riêng trace_queue_zero_qualification, manifest 4e37bdc8cb1b081dd493c8f711161e3c7276823404bc8bcd40099b393a44a5f9: run_01–07 PASS; run_08 FAIL trước arm; run_09–10 NOT RUN. Batch đã dừng ở lỗi đầu tiên, không retry. Giữ raw outcome và nguyên giới hạn.

Bằng chứng mới mạnh hơn trace cũ: actual publish sequence 67 bắt đầu 82667346028887 ns, kết thúc 82667640398355 ns, elapsed 294.369468 ms; thread CPU 0.466975 ms. Watchdog expired tại 82667600855484 ns, command age 300.924 ms, nằm bên trong actual publish call. Trace dropped=0/completed=true. Supervisor từ chối arm vì downstream=expired; mọi publish đều zero. Không có native stack hoặc proc sampler theo TID trong batch này; chưa xác định lock hoặc phân biệt blocking với scheduling ở chính lần này.

Bản sửa queue không loại bỏ publish delay: lỗi logger đã được fault-injection xác nhận nhưng không được coi là lời giải historical timeout. Đây là tái hiện mới của actual publish stall, có timestamp tách logger. Không hồi tố gán root cause cho run lịch sử. B1b BLOCKED. Bước chẩn đoán kế tiếp cần thu stack native của publish trong fixture ROS zero-only cô lập, trước khi mở lại Gazebo qualification. Không chạy motion.

Evidence: ai/evidence/trace_queue_zero_qualification/outcomes.json, runs.csv, failure_timeline.json, run_08/ và frozen_manifest.json. Regression source vẫn 208 pytest PASS / hai package build PASS, source và tracked diff đã frozen không thay đổi trong batch.


## Queue delivery correction và xác minh disarmed — 2026-12-06

Queue trace đã đổi từ `queue.Queue` có mutex sang bounded adapter trên CPython `SimpleQueue`: capacity token giới hạn 8192 record, sentinel shutdown có slot riêng, writer trả capacity khi nhận record. Producer dùng `SimpleQueue.get_nowait/put`; không gọi `Queue.mutex` hoặc API private `_put`. Khi capacity thực sự cạn, drop được đếm và acceptance vẫn fail. Shutdown không xóa record đang chờ. Test concurrent producer và writer đang xử lý record kiểm tra FIFO từng producer, không mất record, overflow bị đếm và close bảo toàn record.

Verification source hiện tại: 209 pytest PASS; hai ROS package build PASS; py_compile và `git diff --check` PASS. Exit codes đầy đủ trong `ai/evidence/trace_queue_delivery/exit_codes.txt`.

Actual full-stack disarmed runs:

| Run | Publish zero | max actual publish | Dropped | arm | Result |
|---|---:|---:|---:|---:|---|
| run_01, queue cũ | 438 | 11.135 ms | 2 | 0 | evidence incomplete |
| run_02, SimpleQueue | 440 | 3.345 ms | 0 | 0 | trace complete |
| run_03, SimpleQueue | 415 | 12.070 ms | 0 | 0 | trace complete |

Tất cả process exit0, observer không lỗi, watchdog không expiry, nonzero không phát. Native capture không trigger do direct publish dưới 50 ms. Run_01 giữ nguyên; không relabel. Đây xác nhận queue sửa được completeness trong hai nominal runs, chưa chứng minh nó là nguyên nhân stall 294 ms.

B1b vẫn BLOCKED. Historical timeout 304.510 ms/trace bao 318.592 ms vẫn UNRESOLVED. Run_08 mới đã đo direct actual publish 294.369 ms, CPU 0.467 ms, expiry xảy ra bên trong publish; chưa có native stack tại thời điểm đó. Causal function/thread blockage chưa xác định. Không đổi QoS/executor/watchdog threshold, không chuyển động.

Raw evidence: `ai/evidence/trace_queue_delivery/`, `ai/evidence/trace_queue_zero_qualification/run_08/`, `ai/evidence/actual_disarmed_native/run_01..run_03/`, cùng code/scripts trong `ai/evidence/isolated_publish_native/`. Branch `feat/gazebo-policy-adapter`, HEAD `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`. No commit/push/merge.


## Strict zero-only verification after nonblocking trace queue

Hai strict preflight độc lập trên code fingerprint mới PASS: `run_strict_01` và `run_strict_02`. Mỗi lượt owner GID/PID/start-time ổn định, status downstream nguồn fresh (10.896 ms và 5.658 ms khi arm), epoch0, explicit arm được chấp nhận, zero observation 1.003 s / 1.005 s, stop ack có correlation, final commands zero, shutdown trace completed và dropped=0. Watchdog receives lần lượt 119 / 170; max lease age 103.441 / 131.074 ms (<300 ms), expiry=0. Native stack trigger không xảy ra vì không có publish >50 ms.

Đây là hai PASS mới; không hoàn tất 10-run qualification và không xóa run_08 FAIL. Producer queue sửa đã có contention/fan-in tests, full regression 209 passed, hai ROS builds, py_compile/diff-check exit0. Motion gate vẫn BLOCKED đến khi actual publish stall được giải thích và qualification được phê duyệt/hoàn tất. Không chạy PPO/SAC.

Raw: `ai/evidence/actual_disarmed_native/run_strict_01/`, `run_strict_02/`, `strict_runs_summary.json`; manifest source queue và regressions: `ai/evidence/trace_queue_delivery/`.


## Strict run thứ ba có direct native observer

`run_strict_03` PASS validator: explicit arm epoch0, owner metadata 101.596 ms ổn định, downstream status 31.760 ms tuổi lúc arm, cửa sổ zero1.004 s, stop ack correlated, watchdog max age130.089 ms, 116 receives, final zero, shutdown trace dropped0. Direct publish không chạm trigger50 ms nên native stack không có. Cùng boot `ea28c212-0d30-44cc-b9fd-3ed571f00fdf`; observer không lỗi.

Ba strict PASS sau queue fix là reliability samples, không giải thích run_08 FAIL và không đủ thành 10-run qualification. `run_08` actual publish294.369 ms / CPU0.467 ms / expiry300.924 ms vẫn là dấu hiệu mạnh nhất. Cause trong FastDDS/RMW/kernel chưa xác định. B1b remains BLOCKED.

Raw: `ai/evidence/actual_disarmed_native/run_strict_03/`; tổng hợp `strict_runs_summary.json`. Regression source code queue hiện tại: 209 passed, 2 packages build, py_compile và diff check PASS tại `ai/evidence/trace_queue_delivery/`.


## Audit độc lập 10/10 strict zero-only sau sửa trace queue

Đã audit trực tiếp raw artifacts run_strict_01..10: mỗi run riêng PID/GID, owner ROS duy nhất trùng GID supervisor, status source fresh lúc arm, epoch0, arm accepted, cửa sổ zero đủ một giây, stop request/receipt/ack theo thứ tự, final CSV và từng supervisor publish đều zero, không watchdog expiry trước stop, trace writer completed và dropped0, observer exit sạch. Tất cả 10/10 PASS. Max lease age toàn batch <300 ms (giá trị từng run trong strict_10_run_audit.json). Batches chạy tuần tự, ROS_DOMAIN_ID tái dùng 214 nhưng mỗi Gazebo partition riêng; không có hai run đồng thời. Ghi rõ điều này thay vì gọi domain độc lập.

Kết quả này đạt zero-only pre-arm reliability trên code hiện tại và khắc phục vấn đề thiếu log của queue. Nó không chứng minh actual publish stall đã được sửa: lần FAIL run_08 của qualification trước có direct publish294.369 ms, thread CPU0.467 ms và watchdog expiry. Mười run mới không tái hiện để stack trigger. Do đó historical/runtime stall root cause vẫn UNRESOLVED. Candidate-to-final SAC suppression và runtime subscription exception cũng vẫn cần được xem xét trước policy motion. B1b overall chưa complete; không chạy policy movement.

Evidence: `ai/evidence/actual_disarmed_native/strict_10_run_audit.json` và `run_strict_01..10/`; regression: `ai/evidence/trace_queue_delivery/exit_codes.txt`.


## Cập nhật xác minh Gate 1

[Báo cáo quyết định Gate 1](b1b_gate_resolution_2026-12-06.md) ghi hai phiên disarmed mới, gồm một cửa sổ 35 giây. Các phiên này xác minh observer và chỉ có lệnh zero. Nguyên nhân các lần hết lease vẫn chưa được đóng, nên không tính vào qualification sau sửa lỗi.


## Kết quả sau khắc phục Fast DDS và teardown

Cấu hình supervisor loopback UDPv4 và teardown mới đạt 10/10 strict zero-only preflights. Lần thử trước dừng 1 PASS, 1 FAIL do SIGSEGV khi teardown Gazebo. Xem [bản sửa và bằng chứng](fastdds_loopback_remediation.md).
