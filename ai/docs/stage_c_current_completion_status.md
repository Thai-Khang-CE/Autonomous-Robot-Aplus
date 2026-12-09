> **Trạng thái cập nhật 2026-12-08:** B1b bounded safety đã có bằng chứng PASS; PPO/SAC pilot 5/15/45 giây ở 0,07 m/s, ±0,15 rad/s đều chuyển động hướng goal và dừng an toàn, chưa tới goal. Episode SAC dài hơn FAIL `scan_stale` khi armed; dừng mở rộng motion. Đã tái hiện và sửa riêng race timestamp trong observer, zero-only 120 s sau sửa PASS. Đang kiểm chứng no-motion cấu hình vật lý 2 ms để cải thiện headroom sensor. Stage C chưa hoàn thành, held-out benchmark chưa chạy. Các trạng thái ngày 2026-12-07 bên dưới là lịch sử. Xem [pilot hiện hành](navigation_policy_pilot_results.md), [race observer](observer_freshness_race_analysis.md) và [snapshot v4](stage_c_runtime_freeze.md).

# Stage C-SIM — current completion status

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


**Checked:** 2026-12-07
**Branch / HEAD:** feat/gazebo-policy-adapter / 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158
**Quyết định hiện hành.** Stage C chưa hoàn thành. Nav2 pilot từng đạt đích và teardown đã được sửa, xác minh zero-only. Hai pilot PPO/SAC cũ hết giờ. Cổng benchmark còn BLOCKED vì chưa đủ bằng chứng điều hướng theo ground truth và độ ổn định heartbeat trên profile hiện hành. [Bằng chứng mới nhất](stage_c_nav2_cleanup_and_policy_feedback.md).

## Ảnh chụp trạng thái trước các lần tái xác minh

Ở mốc này phép dừng giới hạn chưa thấy đủ chuyển động odometry. Kết quả chi tiết được giữ ở dưới, các lượt chạy mới nằm trong những mục cập nhật cuối tài liệu.

## What is complete

- Offline Stage C protocol and parameter rationale are documented. Working sample-size plan: 300 held-out scenarios (100 open, 100 indoor, 100 narrow) and 90 validation scenarios; 300 is a project planning choice, not a verified formal capstone acceptance requirement.
- Scenario manifest v3 has frozen IDs and prior integrity/geometry validation.
- Offline metric calculations and tests exist.
- Latest current-source regression after the evidence-writer correction: 329 pytest tests PASS, compileall PASS, both ROS packages build PASS, and git diff --check PASS.
- Two strict zero-only default-renderer sessions passed before the bounded motion attempt; one checked the independent abort guard and kept all final commands at zero.

## Blocking result

The bounded 0.02 m/s, 0.2 s pulse did not produce enough observed motion to qualify stopping. The supervisor recorded three nonzero publish calls; the Gazebo watchdog recorded three nonzero wheel-target samples. Maximum Gazebo pose displacement from the recorded initial pose was 0.00004562 m. The runner failed its required pre-stop odometry motion assertion. Watchdog emergency-stop occurred 0.659165 s after the explicit trigger and the separate abort service completed 0.762726 s after it, but those latencies do not prove deceleration from a measured moving state.

The raw odometry CSV and exception-stop snapshot were missing in this run. A runner correction now saves these core artifacts independently on subsequent failures and records whether the observer thread is alive. The helper has three focused unit tests and was included in the 329-test full regression. This improves evidence capture; it does not make the failed motion run pass and has not yet been exercised in a new Gazebo session.

No additional motion was run after this failure. The exact low-displacement mechanism is not confirmed. The historical 304.510 ms watchdog expiry and 318.592 ms publisher-latency event also remain **UNRESOLVED**.

## Stage C work packages

| Work package | Status |
|---|---|
| C0 offline protocol, metrics, scenario manifest | **PARTIAL PASS** — protocol/manifest/metrics are prepared; formal approval, verified checkpoint hashes, complete episode evidence pipeline and runtime readiness remain open |
| B1b/C1 policy and controlled-motion qualification | **BLOCKED** — current moving-stop evidence does not meet the odometry/ground-truth acceptance precondition |
| C2 Nav2/PPO/SAC held-out benchmark | **NOT RUN** |
| C3 analysis/optimization/retraining | **NOT RUN** |
| C4 simulation release assessment | **NOT RUN** |

No policy checkpoint was found in the searched workspace paths; no Stage C checkpoint identity has been verified. No goal was reached in a Stage C episode. The 300 × 3 benchmark has not started; no success, collision, timeout or SPL rate is available.

## Exact scope and limits

- Gazebo only; no physical hardware.
- No training, tuning, push, merge, main or Overleaf change.
- The watchdog 300 ms and emergency-stop 0.85 s acceptance values were unchanged.
- No local commit was created.
- The dirty working tree, including earlier user changes and historical evidence, remains preserved.

The motion gate must be reviewed before any further motion attempt. Passing offline tests or zero-only readiness does not satisfy that gate.

## Cập nhật tái xác minh ngày 2026-12-07

Đã tìm và xác minh lại checkpoint PPO/SAC seed 0, gồm replay CPU. Pre-arm zero-only và abort độc lập PASS. Lần moving-stop tiếp theo có odometry 0,01422 m/s trước trigger và xác minh offline thời điểm bắt đầu dừng trong 0,081 s, nhưng **FAIL** vì supervisor phát một lệnh khác zero khoảng 7,947 ms sau trigger, trước lúc xử lý callback stop. Kết quả mới thay thế mô tả blocker hiện hành phía trên. Gate B1b/C1 vẫn **BLOCKED** và C2–C4 tiếp tục **NOT RUN**. [Kết quả và trace](stage_c_stop_trigger_ordering.md).

## Cập nhật xác minh stop và pilot

Ba phép dừng theo deadline PASS trên cùng world validation, gồm đi thẳng và hai hướng quay kết hợp. Gate zero-only của cấu hình pilot Nav2 đích gần FAIL vì LiDAR/TF quá tuổi và heartbeat abort bị gián đoạn. Không phát goal hoặc lệnh chuyển động trong hai lần kiểm tra pilot. Pilot, PPO/SAC closed-loop Stage C và benchmark vẫn NOT RUN. [Kết quả mới và giới hạn](stage_c_scheduled_stop_verification.md).

## Cập nhật runtime Nav2

Kiểm tra AMCL/Nav2 và metadata topic Gazebo đã chuyển sang API trực tiếp. Cấu hình llvmpipe 2 luồng xác nhận unique command và arm bằng zero, rồi FAIL vì gap LiDAR native 500 ms. Giữ cổng pilot BLOCKED, chưa gửi goal. [Báo cáo kiểm tra và các nguyên nhân phân biệt](stage_c_nav2_runtime_stability.md).

## Cập nhật pilot Nav2 đạt đích

Nav2 đã hoàn thành một pilot Gazebo đích 0,60 m và đạt ground-truth 0,2436 m với dwell 1,012 s. Cấu hình thử: Nav2 composed, bản sao world 2 ms, LiDAR 30 Hz, native abort và giới hạn 0,02 m/s / ±0,04 rad/s. Cleanup container còn SIGSEGV, kể cả khi chỉ gửi tín hiệu tới launch owner. Chính thức hóa benchmark, PPO/SAC piloting và benchmark held-out chưa chạy. [Chi tiết run và giới hạn](stage_c_nav2_composed_pilot.md).

## Cập nhật teardown và pilot PPO/SAC — 2026-12-07

Teardown Nav2 trên cấu hình pilot đã PASS zero-only hai lần sau khi dùng bản vá Jazzy lifecycle manager và giữ thư viện behavior trong vòng đời container. Lần source chính thức xác nhận mã thoát container 0 và 427 lệnh cuối đều zero. Trong hồ sơ cũ, PPO và SAC đã chuyển động rồi dừng khi hết 120 s mô phỏng, cả hai chưa đạt đích. PPO dừng ở vùng goal theo odometry dù ground truth còn cách 0,521 m. SAC bị supervisor từ chối scan `+Inf` do cấu hình no-return khác worker, đã đồng bộ và xác minh replay. Lượt này chỉ chạy zero-only. Gate benchmark vẫn BLOCKED vì còn xác minh pilot chính xác theo ground truth và độ ổn định heartbeat nhiều phiên. [Báo cáo và raw evidence](stage_c_nav2_cleanup_and_policy_feedback.md).

## Cập nhật B1b — arm-race và cổng tích hợp (2026-12-07)

Đã xác định nguyên nhân của lần SAC pre-arm failure: supervisor chuyển candidate khác zero khi watchdog vẫn zero_only; watchdog latch invalid_command và từ chối arm downstream. Supervisor hiện bỏ candidate trong giai đoạn chờ status leased mới, zero wheel target, cùng boot/PID/epoch và process identity. Toàn bộ 350 pytest, hai ROS package build, compileall, py_compile và diff-check PASS.

Lần tích hợp zero-only sau sửa dừng trước arm vì verifier không nhận được xác nhận dịch vụ E-stop. 11 lệnh cuối đều zero, 84 receive/refresh, watchdog zero_only, không có arm hay chuyển động. Kết quả này không xác minh handshake mới; B1b motion gate vẫn **BLOCKED**, SAC/PPO tiếp tục **NOT RUN**. Historical watchdog 304.510 ms và publish 318.592 ms vẫn **UNRESOLVED**. Báo cáo arm-race: supervisor_downstream_arm_race.md.

## Cập nhật 2026-12-08 — native E-stop probe và candidate boundary

Native read-only readiness probe đã qua fixture có subscription và tích hợp Gazebo zero-only; explicit arm/lease acknowledgement đã quan sát. Candidate tạo trước ack nhưng đến sau ack được tái hiện bằng regression FAIL và đã sửa; 370 tests PASS. Ba phiên zero-only khác mục tiêu PASS, không có chuyển động. Lỗi timing lịch sử vẫn UNRESOLVED, B1b motion acceptance chưa hoàn tất. Chi tiết và raw evidence: [estop_probe_recovery.md](estop_probe_recovery.md).


## Cập nhật 2026-12-08 — zero-only, moving-stop và SAC window

Sau bản sửa readiness probe/candidate cutoff, zero-only qualification PASS10/10 (1080 final command đều zero; max lease age156,532 ms). Synthetic forward và cung kết hợp ±0,04 rad/s đều có chuyển động đo được và stop Gazebo/odometry trong giới hạn. SAC bounded0,5 s **không đạt motion precondition**: arm CLI mất642,668 ms, trong lúc test deadline500 ms tính từ trước arm; fresh lease ACK tới muộn nên supervisor giữ zero và stop. Worker có nonzero candidates, nhưng toàn bộ569 `/cmd_vel` cuối zero, watchdog latch emergency_stop/zero wheel target, pose không đổi. Không retry SAC. B1b vẫn **BLOCKED** vì chưa xác minh SAC actual policy motion trên integration cuối. Stage C C0 offline tiếp tục PARTIAL PASS; PPO/SAC goal episodes và held-out benchmark NOT RUN. Historical timing/rclpy root causes vẫn UNRESOLVED. Chi tiết: [SAC window report](sac_bounded_window_analysis_2026-12-08.md); raw trong `../evidence/estop_probe_diagnosis_20261208_01/`.
<!-- STAGE_C_C4_ASSESSMENT_2026_12_09 -->


## Addendum — cập nhật 2026-12-09 (plan v9)

Plan v9 có hai policy episodes được xác thực trên cùng open scenario: PPO và SAC đều tới goal; mỗi method n=1. Attempt Nav2 sau đó bị dừng khi command adapter từ chối Twist zero mang source timestamp cũ 316 ms. Supervisor emergency-stop; watchdog không ghi lease expiration, nhưng stop-latency observation không verified. Nav2 container cleanup return code -11 chưa rõ nguyên nhân. Run Nav2 không được tính success và không chạy retry.

C2 hiện có 2/900 accepted policy entries, 1 Nav2 safety-aborted attempt, 897 entries NOT RUN. C3 mới có phân tích mô tả; không đủ dữ liệu để tuning hoặc kết luận thuật toán. Báo cáo C4 ngày này quyết định **NO-GO**; Stage C-SIM/release chưa hoàn tất. Formal acceptance specification vẫn unverified. Xem [C3 analysis](stage_c_c3_partial_analysis_2026-12-09.md), [C4 release assessment](stage_c_c4_release_assessment_2026-12-09.md) và raw Nav2 evidence dưới evidence plan 09.



## Addendum — chẩn đoán offline tiếp theo, 2026-12-09

Đã kiểm tra installed velocity smoother chỉ với zero trên topic chẩn đoán: 6 output giữ source stamp, tuổi tối đa 278.8 ms, process exit 0. Cấu hình giữ stamp đầu vào giải thích cơ chế stamp lặp; chưa đủ timestamps để phân rã tuổi 316 ms của full Nav2 attempt.

Môi trường benchmark đã bỏ sót lifecycle overlay từng được kiểm định. A/B fixture không actuator tái hiện stock lifecycle container -11, còn patched overlay thoát sạch. Đây là bằng chứng môi trường và minimal-fixture, chưa xác minh library mapping của full Nav2 PID đã kết thúc hoặc khẳng định đã sửa toàn bộ full-stack -11.

Chi tiết và raw evidence: [chẩn đoán Nav2](nav2_stale_stamp_and_overlay_diagnosis_2026-12-09.md). Không có Gazebo motion mới. C4 giữ NO-GO; goal toàn bộ Stage C còn active.


## Addendum — full-stack zero-only sau dependency guard, 2026-12-09

Lifecycle dependency guard đã được thêm vào benchmark runner: stock library bị từ chối; actual loader mapping/hash của overlay phải khớp qualification receipt. Phiên Gazebo zero-only với đúng overlay **PASS**: 429 final commands zero, 0 watchdog expiry, ground-truth drift 0, explicit arm/stop accepted, Nav2 container exit 0 và cleanup không còn process sống. Không goal/policy/motion; không moving-stop measurement.

Current regression: **760 pytest PASS**, 2 ROS packages build PASS, compileall/diff-check PASS. Failure đầu do thiếu workspace overlay được giữ cùng raw logs. Plan v9 không resume vì current source/config thay đổi. Lỗi Nav2 source-command age 316 ms khi điều hướng chưa định vị đầy đủ; C2 motion vẫn BLOCKED và C4 giữ NO-GO. Xem [chẩn đoán cập nhật](nav2_stale_stamp_and_overlay_diagnosis_2026-12-09.md), raw evidence `ai/evidence/nav2_stale_stamp_diagnosis_20261209/`.


## Addendum — delivery margin và integer-time fix, 2026-12-09

Đã kiểm định candidate Nav2 chỉ giảm upstream velocity_timeout từ 0.3 xuống 0.2 simulation seconds. Consumer source-age limit 0.3 sim s, watchdog 0.3 wall s và stop limit 0.85 wall s giữ nguyên. A/B zero-only với delay chèn xác nhận margin tốt hơn nhưng không chứng minh root cause của historical command-age 316 ms.

Candidate qua zero-only, arc moving-stop và Nav2 validation pilot 5/15/60 wall seconds; các pilot có chuyển động thật, 0 command rejection, container exit 0, stop trong 0.85 s. Chưa tới goal. Không tính vào held-out metrics.

Validation episode đầy đủ sau đó FAIL verifier dù native watchdog chạy đúng 120000000000 ns. Root cause mới đã xác định: float 7.948 + 120.0 lớn hơn 127.948 một lượng rất nhỏ. Đã sửa sang integer-nanosecond comparison; tests kiểm tra deadline -1/0/+1 ns. Offline replay xác nhận timeout và đo stop 0.020883/0.020977 s (Gazebo/odom); raw run vẫn giữ FAIL.

Regression sau fix: **766 pytest PASS**, compileall/diff-check PASS, exit 0. Hai ROS packages build PASS trước Python-only boundary fix, source C++/launch không đổi. Runtime sau fix boundary NOT RUN ở vòng này; giữ gate review/requalification trước held-out. **C4 vẫn NO-GO và goal Stage C còn active.**

[Báo cáo đầy đủ và raw paths](nav2_delivery_margin_verification_2026-12-09.md). Không có commit/push/merge/main/Overleaf changes.


## Addendum — terminal command window, 2026-12-09

Native timeout120s đã lộ race mới: supervisor publish nonzero thật sau terminal617215ns trong validation FAIL. Downstream vẫn latch zero. Sửa đang kiểm định: local cutoff native_arm+119s, explicit ACK/confirm trước motion, dành1s cuối cho zero; hard120s/300ms/0.85s không đổi. Phải freeze mới và áp dụng cùng Nav2/PPO/SAC trước benchmark tiếp.

819 tests PASS, compileall/diff-check0; 2 ROS packages build0. Zero-only runtime đầu tiên FAIL scan_stale ở sim19.345s; final commands đềuzero, không motion, không watchdog expiry, cleanup0. Chưa tới cutoff nên guard runtime NOT RUN đến deadline; không retry tự động. C2 chỉ có các historical accepted entries đã ghi, không thêm benchmark sample. C3 partial; C4 vẫn NO-GO, goal StageC còn active. [Chi tiết và raw paths](terminal_command_window_verification.md).


## Addendum — source checkpoint trước push được user yêu cầu,2026-12-09

2ms disarmed profile tạo margin sensor tốt hơn trong phép đo ngắn. Full-stack zero_native_timeout_physics2ms_01 rawFAIL do verifier so status sample time với timeout Trace time trong cùng update; đã xác định chính xác8.768microseconds và giữFAIL. Sau correction có824testsPASS; runtime mới zero_native_timeout_physics2ms_02 **PASS** đủ120sim seconds, lease refresh trong drain tối đa56.211ms wall; không nonzero/motion. Chi tiết terminal_command_window_verification.md.

Đây là zero qualification của candidate2ms, chưa moving-stop/navigation trên profile này. User yêu cầu push toàn bộcode với authornvviet05/no-coauthor; source snapshot không phải C4release. C4 vẫnNO-GO và goal đầy đủ StageC còn active.
