# Runtime latency trước pre-arm

**Quyết định hiện hành2026-12-08:** blocker tích hợp/startup đã được gỡ theo22 kiểm tra có chứng cứ;10/10 zero-only, bounded PPO/SAC/fault, supervisor/bridge SIGSTOP và SIGKILL đều đạt đúng phạm vi. [Trang trạng thái cổng hiện hành và raw evidence](b1b_gate_status.md). Full goal navigation/Stage C chưa hoàn tất; các trạng thái và failures dưới đây là lịch sử, không relabel.


## Cập nhật mới nhất — clock WSL và qualification đã sửa, 2026-12-08

**Runtime pre-arm blocker đã được gỡ trên profile có kiểm định.** Đo Windows QPC phát hiện WSL MONOTONIC chậm3.108% khi Ubuntu timesyncd chạy đồng thời Hyper-V implicit sync. Đã tắt timesyncd, giữ Hyper-V, không đổi clocksource/QoS/executor/safety limits. Cửa sổ cuối866.735s có rate error+102.55ppm.10/10 zero-only PASS trên cùng source fingerprint,1237 final commands toàn zero, max lease143.537ms; cooperative shutdown/trace complete, không forced kill.

Bounded arc và PPO/SAC0.8s có chuyển động thật, stop PASS. Correlated SAC E-stop mới dừng .026012/.053767s; SAC inference timeout .197447/.241749s; PPO LiDAR loss .289301/.360209s (Gazebo/odom), đều dưới .85s, no automatic re-arm.430 pytest,2 ROS package builds,67 Python compile và diff-check PASS hiện tại. Watchdog300ms, heartbeat250ms và stop.85s giữ nguyên.

**Phạm vi PASS là startup/bounded integration và các fault đã thử; toàn bộ B1b/Stage C chưa hoàn tất.** Goal chưa đạt; dài hơn/benchmark NOT RUN trong lượt này. Fallback supervisor/command-bridge SIGSTOP từ nonzero đã PASS mới: .311467/.336671s và .276607/.337303s, trước primary E-stop; no auto re-arm. SIGSTOP không được gọi là SIGKILL termination. Historical304.510ms/318.592ms/rclpy vẫn UNRESOLVED, không relabel FAIL. Các quyết định BLOCKED/PASS cũ phía dưới là lịch sử theo run/fingerprint.

[Phân tích root configuration, bảng toàn bộ kết quả, giới hạn và raw evidence](wsl_clock_rate_remediation.md) · [Tổng hợp có thể kiểm tra](../evidence/wsl_clock_rate_recovery_20261208/current_verification_summary_v2.json).


## Cập nhật hiện hành — shutdown và sender timer gap, 2026-12-08

**B1b vẫn BLOCKED vì runtime trước arm; shutdown đã qua10/10 zero-only.** Đã đo thêm gap187.056ms: native wait165.651ms trên CPython GIL mutex, gồm blocked109.063ms và runnable56.547ms. Actual GIL-owner sampling đã được kiểm chứng; owner của chính wait dài vẫn chưa xác định. Đây là bằng chứng mới, chưa phải correction/historical root cause. Tái sử dụng Stop từ update thread cho validation model, pidfd chờ server exit, writer summary bắt buộc.1279 final commands của batch đều zero, max lease149.276ms, không forced kill. Full regression430PASS, hai ROS package build/py_compile/diff-check PASS; first regression setup failure được giữ.

PPO kế tiếp FAIL trước arm: watchdog311.737ms; có314.861ms không gọi publish, timer gap323.198ms; lần publish kế tiếp chỉ0.417ms.376 observed final commands đều zero và pose/targets không đổi. SAC sau failure NOT RUN. Chẩn đoán no-arm với native wait và `/proc` chưa tái hiện delay; không có runtime fix được chứng minh, không dùng run khỏe để xóa failure. Historical304.510ms/318.592ms/rclpy vẫn UNRESOLVED.

[Lifecycle và10-run evidence](cooperative_shutdown_verification.md) · [Runtime diagnosis, các lỗi tooling và raw traces](runtime_prearm_stall_analysis.md). Những quyết định ở các phần dưới là lịch sử theo run/fingerprint, không thay thế cập nhật này.


## Quyết định

BLOCKED về nguyên nhân runtime. Một chu kỳ chẩn đoán gồm fixture minimal, expanded và một strict zero-only đều PASS. Strict arm được chấp nhận dựa trên status nguồn mới trong epoch 0, sau đó dừng có tương quan. Không tái hiện khoảng publish 318,592 ms. Chưa có correction cho middleware hoặc scheduling được chứng cứ hỗ trợ. Historical expiration 304,510 ms và nguyên nhân khoảng publish 318,592 ms tiếp tục UNRESOLVED. Chuỗi 10-run qualification riêng NOT RUN.

## Đính chính timeline cũ

Trong startup_readiness/strict_1, sequence 5 của supervisor bắt đầu publish ở 1513859777403 ns và trả về ở 1514178369309 ns, elapsed 318,591906 ms. Watchdog expired ở 1514116673479 ns, nằm trong khoảng này. Callback bridge trước đó ở 1513812153938–1513812822650 ns chỉ dài 0,668712 ms. Callback kế tiếp ở 1514177808455–1514177919794 ns dài 0,111339 ms, kết thúc trước supervisor publish-return. Khoảng 365,654517 ms là khoảng giữa hai callback entry. Callback dài nhất cả lượt là 14,201343 ms. Vì vậy câu “callback took 365,655 ms” cần đọc thành khoảng callback entry.

Các mốc overlap xác nhận khoảng gián đoạn ở đường publish và khoảng nhận bridge bao quanh expiration. Twist không có ID xuyên suốt. Không đủ căn cứ gán sequence 5 cho callback cụ thể. TID supervisor cũ không được log, còn callback bridge ngay vùng này dùng thread 721 của process 721.

Supervisor gọi rclpy.spin với SingleThreadedExecutor mặc định, timer steady 50 ms và các subscriptions trong default mutually exclusive callback group. Python publisher.publish lấy handle rồi gọi native __publisher.publish. Handle/context, chuyển đổi Python-message, RMW và scheduling đều có thể góp phần vào elapsed bên trong call. Bridge parameter_bridge dùng rclcpp::spin, single-threaded executor, default callback group. Snapshot còn có Gazebo clock callback thread và topology subprocess của supervisor, cùng writer thread. Cấu hình này không được đổi trong chu kỳ.

## Chẩn đoán hiện tại

Bổ sung tid và thread_cpu_ns vào logger Python. Bridge diagnostic dùng hàng binary năm uint64 gồm sequence, monotonic_ns, tid, code, cpu_ns. Field CPU dùng CLOCK_THREAD_CPUTIME_ID, wall dùng CLOCK_MONOTONIC. Python dùng thread_time_ns và monotonic_ns. Không trừ CPU-clock giữa hai thread. Boot IDs khớp trong mỗi run. Local sequence bridge liên tục, sáu mốc chuyển đổi/publish hoàn tất và ROS shutdown trace có mặt.

Hai lần đọc clock không atomic. Một số mẫu ngắn có CPU duration lớn hơn wall duration, vì thứ tự đọc clock và độ chính xác môi trường WSL. Không dùng phần wall trừ CPU của các mẫu đó để định lượng scheduler. Mẫu wall lớn/CPU nhỏ chỉ chứng minh elapsed chưa được giải thích bằng CPU execution của thread, vẫn gồm blocking và descheduling.

| Run | Supervisor publish median/max wall ms | Bridge callback median/max wall ms | Max lease age ms | Kết quả |
|---|---|---|---:|---|
| minimal | 0,431 / 6,851 | 0,113 / 9,639 | 129,959 | PASS, fixture không arm |
| expanded | 0,352 / 8,423 | 0,119 / 17,720 | 139,108 | PASS, fixture không arm |
| strict | 0,331 / 10,059 | 0,110 / 24,349 | 206,277 | PASS, explicit zero-only arm |

Strict supervisor publish lớn nhất dùng TID 1946, wall 10,059 ms và CPU 4,765 ms. Bridge callback lớn nhất dùng TID 1805, wall 24,349 ms và CPU 0,099 ms. Bridge entry gap lớn nhất strict 197,363 ms, vẫn thấp hơn timeout. Đây là dữ liệu chu kỳ hiện tại. Không suy ngược sang failure cũ.

## Scheduler, GIL, resource và overhead

perf executable không có sẵn. Root có thể liệt kê sched tracepoints nhưng kernel-wide sched tracing chưa bật trong phép thử nhằm giữ overhead giới hạn. Đây là lựa chọn chẩn đoán của lượt này, không phải kết luận WSL không hỗ trợ scheduler tracing. Sampler đọc /proc task stat, schedstat, wchan, context switches, PSI và load mỗi 100 ms. File environment.log có sample schedstat của shell bằng zero, còn resource log của các task có bộ đếm khác zero. Wchan quan sát các thread ngủ futex, socket, pipe và epoll. Những mẫu này không định vị được native lock trong call publish. Không có trace GIL acquisition, futex ownership hoặc native stack ở thời điểm failure. CPU saturation, rendering contention, GIL và DDS blocking tiếp tục là giả thuyết.

Strict CPU PSI avg10 cuối 2,52 phần trăm, memory PSI avg10 bằng zero. Các snapshot toàn tiến trình không chứng minh nguồn delay ở một thread cụ thể. Sampler thực hiện file I/O ngoài supervisor và bridge, nhưng vẫn có thể cạnh tranh CPU/filesystem. Chưa có run không sampler để định lượng chi phí này.

Minimal tắt timer/status trace của Python, vẫn giữ publish, CPU clock, bridge và watchdog traces. Expanded thêm timer/status events. Đây là hai mẫu độc lập, không có kiểm soát tải hệ thống để gán chênh lệch latency cho logger. Max supervisor elapsed tăng 1,573 ms, median giảm 0,078 ms. Max callback tăng 8,081 ms. Chưa có bằng chứng instrumentation gây khoảng hở 300 ms trong các run mới. Phép đo chi phí riêng được lưu trace_cost.txt, không thay thế đo pipeline.

## Readiness và acceptance

Offline test delayed source status 400 ms bị từ chối; test epoch, future/NaN/missing/duplicate source time PASS trong bộ 155 test. Strict thực tế yêu cầu arm đúng một lần. Status nguồn ở wall 6807,183606, arm trace ở wall 6807,207069968, tuổi khoảng 23,464 ms. Epoch 0. Arm accepted, sau đó explicit stop. Watchdog targets zero, command trace và CSV toàn zero. Validation dùng status raw, source epoch boundary và ownership snapshot.

Expiration trước arm là hành vi fail-closed của watchdog khi đã nhận command rồi lease mất freshness. Theo hợp đồng preflight hiện tại đó vẫn là operational FAIL. Không thay acceptance vì fail-closed đã hoạt động. Chu kỳ mới có một strict PASS, chưa đáp ứng 10/10.

## Hồi quy và evidence

155 pytest PASS, hai ROS package build PASS, py_compile và git diff --check exit 0. Lệnh trong ai/evidence/runtime_latency/regression.sh. Bridge CPU overlay build exit 0, log bridge_build.log và bridge_cpu.hpp. Raw mỗi run gồm supervisor.jsonl, bridge-PID.bin, watchdog.jsonl, resources.jsonl, endpoint snapshots, explicit arm nếu có, clock và stop logs. Scripts run.sh, analyze.py, validate.py và các summary JSON tái lập phép tính. Các lượt đều exit 0. Frame binary cũ bốn uint64 phải dùng parser cũ.

Working tree vẫn chưa commit, mọi evidence lịch sử được giữ. Branch feat/gazebo-policy-adapter, HEAD 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158. Git status/diff summary chính xác trong ai/evidence/runtime_latency/git-status.txt và git-diff-stat.txt.

## Chẩn đoán scheduling cuối cùng

Xem focused_scheduling_diagnosis.md và ai/evidence/scheduling_diagnosis. Một strict zero-only FAIL tại owner snapshot vì node name unknown, trước arm. Đã dừng, không retry. Watchdog expired sau abort/cleanup, khoảng 301,222 ms sau publish-return cuối, mục tiêu bánh xe vẫn zero. Không quan sát publication latency lớn trong run này. Scheduler trace filter local PID không tương ứng kernel TID trong WSL; namespace probe xác nhận local PID 519 so với kernel PID 14527. Do đó không phân biệt được scheduler wait, middleware blocking hoặc GIL với trace thu được. Root cause cũ vẫn UNRESOLVED. Reset/re-arm NOT RUN sau gate failure. 155 pytest, hai ROS build, py_compile và diff check PASS hiện tại. Gate 1 BLOCKED.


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


## Actual supervisor và phiên đầy đủ không arm

actual_supervisor_01 (fixture tổng hợp, không simulator/controller): 3565 zero publish; max interval 9.962123 ms, thread CPU 9.307399 ms; không trigger native capture, hai process exit0. Đây không phải acceptance cho cấu hình đầy đủ.

actual_disarmed_native/run_01 dùng actual supervisor + ROS/Gazebo bridge/world, không gọi arm: 438 publish_return zero, max direct interval 11.134566 ms, không watchdog expiry, observer/child exit0. Wrapper diagnostic ghi trạng thái call vào mmap và reject mọi nonzero command. Native capture không trigger vì không có call pending >50 ms. Không tái hiện lỗi.

Tuy nhiên supervisor summary ghi dropped=2, completed=true. TRACE COMPLETENESS FAIL; không tính run này là strict PASS hoặc qualification. Bản sửa queue chọn drop khi mutex bận có thể giảm completeness; nguyên nhân từng drop (full hay mutex busy) chưa được ghi riêng, không suy đoán chính xác từ tổng 2. Cần sửa/kiểm chứng producer queue để vừa không chờ mutex writer vừa giữ được record ở tải nominal; không nới tiêu chí dropped=0. Không chạy thêm Gazebo sau phát hiện này.

Evidence: ai/evidence/actual_disarmed_native/run_01/diagnostic_result.json, supervisor.jsonl.summary.json, proc_observer_summary.json, bridge binary, watchdog traces và diagnostic/sitecustomize.py. Các file historical được giữ. Native stack của stall thực vẫn UNOBSERVED, B1b BLOCKED. Production source không đổi trong lượt; chỉ thêm scripts/evidence. Không dùng pass của fixture làm bằng chứng root cause được giải quyết.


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

Bổ sung phiên chẩn đoán disarmed và xác minh bộ bắt stack ở [báo cáo Gate 1](b1b_gate_resolution_2026-12-06.md). Run 06 có futex wait trong publish và watchdog hết lease trong cùng khoảng. Căn nguyên native chưa xác định. Hai phép thử mới không kích hoạt bắt stack.
