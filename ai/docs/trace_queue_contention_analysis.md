# Trace queue contention và giới hạn phép đo publish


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
