# Chẩn đoán khoảng trễ runtime trước arm trên validation world

## Cập nhật mới nhất — clock WSL và qualification đã sửa, 2026-12-08

**Runtime pre-arm blocker đã được gỡ trên profile có kiểm định.** Đo Windows QPC phát hiện WSL MONOTONIC chậm3.108% khi Ubuntu timesyncd chạy đồng thời Hyper-V implicit sync. Đã tắt timesyncd, giữ Hyper-V, không đổi clocksource/QoS/executor/safety limits. Cửa sổ cuối866.735s có rate error+102.55ppm.10/10 zero-only PASS trên cùng source fingerprint,1237 final commands toàn zero, max lease143.537ms; cooperative shutdown/trace complete, không forced kill.

Bounded arc và PPO/SAC0.8s có chuyển động thật, stop PASS. Correlated SAC E-stop mới dừng .026012/.053767s; SAC inference timeout .197447/.241749s; PPO LiDAR loss .289301/.360209s (Gazebo/odom), đều dưới .85s, no automatic re-arm.430 pytest,2 ROS package builds,67 Python compile và diff-check PASS hiện tại. Watchdog300ms, heartbeat250ms và stop.85s giữ nguyên.

**Phạm vi PASS là startup/bounded integration và các fault đã thử; toàn bộ B1b/Stage C chưa hoàn tất.** Goal chưa đạt; dài hơn/benchmark NOT RUN trong lượt này. Fallback supervisor/command-bridge SIGSTOP từ nonzero đã PASS mới: .311467/.336671s và .276607/.337303s, trước primary E-stop; no auto re-arm. SIGSTOP không được gọi là SIGKILL termination. Historical304.510ms/318.592ms/rclpy vẫn UNRESOLVED, không relabel FAIL. Các quyết định BLOCKED/PASS cũ phía dưới là lịch sử theo run/fingerprint.

[Phân tích root configuration, bảng toàn bộ kết quả, giới hạn và raw evidence](wsl_clock_rate_remediation.md) · [Tổng hợp có thể kiểm tra](../evidence/wsl_clock_rate_recovery_20261208/current_verification_summary_v2.json).


## Quyết định

**B1b BLOCKED, nguyên nhân runtime UNRESOLVED.** Thay đổi shutdown hợp tác đã qua10/10 zero-only; phép PPO kế tiếp FAIL trước arm ở watchdog311.737ms. Chưa có bản sửa runtime được bằng chứng hỗ trợ; không gọi các lượt chẩn đoán sau đó là post-fix qualification. SAC sau failure, navigation dài và benchmark Stage C **NOT RUN**.

Giữ HEAD `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`, dirty tree và mọi lịch sử. Không đổi300ms watchdog,0.85s E-stop,250ms harness heartbeat, tốc độ/gia tốc, QoS hoặc kiến trúc executor. Bản sửa production trong lượt là lifecycle shutdown trong [cooperative shutdown verification](cooperative_shutdown_verification.md); instrumentation runtime bên dưới chỉ nằm trong evidence/sandbox.

## Lượt PPO làm gate đóng

Raw: `ai/evidence/cooperative_shutdown_validation_20261208/ppo_01/`, gồm `prearm_gap_analysis.json`, supervisor/native watchdog JSONL, CSV clock/odom/final commands, launch/worker logs, source identities và writer summaries.

Supervisor PID/TID29436, watchdog PID29252, cùng boot`52dd9e54-ea03-480f-b64d-38c797ce6fe3` và CLOCK_MONOTONIC. Các mốc source wall của Python và native đối chiếu bằng source/interpreter/boot; sim time tách riêng. Không ghép các Twist bằng payload zero.

| Mốc | Monotonic ns |
|---|---:|
| Supervisor publish49 actual call |27477319883800|
| Gazebo command_receive / lease_refresh cuối |27477329353682 /27477329417842|
| Supervisor publish49 actual return |27477329958569|
| Downstream status callback cuối quan sát trước gap |27477346496785|
| Watchdog expired, age311.737ms, sim2.266s |27477641247340|
| Timer46 bắt đầu |27477642176764|
| Supervisor publish50 actual call / return |27477644819151 /27477645236239|

Khoảng không có lời gọi publish là **314.860582ms**; timer45→46 **323.197916ms**. Publish50 chỉ **0.417088ms**. Expiration nằm trước timer46/publish50. Đây là bằng chứng trực tiếp rằng sender không gọi publish trong phần gap; không phải bằng chứng bridge đã làm rơi lệnh cụ thể. Timestamp receipt/refresh không định danh publish49 độc nhất, dù thứ tự tương thích.

Trong gap, observer vẫn nhận33 clock samples (sim2.234→2.266s), hai odometry messages và bảy status messages. Worker có policy decision/candidate ở khoảng207–247ms sau publish49. Vì vậy không thể nói cả VM đứng yên liên tục suốt315ms. Không có `/proc`/scheduler/native-lock capture trong chính lượt FAIL; không tách được executor, lock/GIL và descheduling. Thread CPU tăng ít không đủ xác định nguyên nhân.

Không arm attempt nào xảy ra.376 observed final Twist đều zero;681 watchdog status đều zero wheel targets và pose`x=-0.85,y=-0.15,yaw=0.463186` không đổi. Fail-closed hoạt động. Expiry trước arm vẫn là **FAIL của strict startup contract**, không bị đổi thành PASS bởi robot chưa chuyển động. Cooperative teardown vẫn sạch, launch0, writer joined/dropped0.

## Thiết kế phép đo và lỗi tooling được bảo toàn

`observation_01` định dùng sitecustomize để cấm arm, nhưng patch tác động imported class; `python -m` lại tạo class dưới`__main__`. Kết quả arm vẫn xảy ra,11 nonzero final commands; PPO xung0.8s dừng Gazebo0.033879s/odom0.263712s. Original runtime PASS giữ nguyên; `diagnostic_classification.json` đánh dấu **FAIL về mục đích zero-only**, không tính vào qualification. Đây là lỗi diagnostic harness, không là bằng chứng đã sửa runtime. Đã thông báo rõ cho người dùng.

`observation_02` FAIL trước tạo simulator vì derived path protocol là str thay vì Path; `observation_03` FAIL trước arm vì derived relative path không tìm thấy independent abort script. Expiry301.093ms ở observation03 thuộc cleanup sau khi supervisor đã ngừng publish; không phân loại thành in-arm failure. Các artifacts/console/exit codes được giữ. Không dùng các lỗi tooling làm nguyên nhân cho PPO311.737ms.

Bản diagnostic đã sửa bằng **unconditional raise ở cùng AST scope trước lời gọi arm đầu tiên**; path protocol/abort helper dùng absolute repository paths. AST và py_compile kiểm tra arm call đứng sau guard. `observation_04/05/06` và`native_07/08/09` xác minh thực tế arm transitions0, nonzero final0. Các run chủ động kết thúc bằng`DIAGNOSTIC_COMPLETE_ZERO_ONLY_NO_ARM`, nên original result FAIL/exit1 vẫn giữ; sidecar chỉ ghi diagnostic completed. Không đổi nhãn thành strict preflight PASS.

## Instrumentation và kết quả

Read-only sampler chạy root chỉ đọc `/proc/<pid>/task/<tid>/{stat,schedstat,syscall,wchan,status}`. Kiểm tra PID/start ticks/boot trong namespace Ubuntu; không nhầm localTID với kernelTID. Không dùng ftrace filter sai namespace, không ptrace-stop process, không đổi global ptrace/scheduler policy. `/proc` reads không atomic; interval khoảng5ms, có thể bỏ lỡ wait ngắn, reader cũng chịu scheduling.

Optional wrappers chỉ trong diagnostic supervisor ghi wall/thread CPU quanh subscription callback, native take, ready callback wait, add/remove node và spin_once. Ghi slow operations>=10ms qua async trace. GC callback cũng theo dõi pause>10ms. Giữ single-threaded executor/default callback groups thực tế; không sửa installed ROS.

Native TLS scope tái sử dụng probe mutex của repo và bổ sung cond/sem wait; LD_PRELOAD chỉ trên supervisor diagnostic. Thư viện ở`/home/nvviet05/robot_aplus_ws/audit_sandbox/libaplus_wait_scope_v2.so`, source`wait_scope_v2.c`, không thêm binary vào source/project artifacts. Scope dùng PyDLL để không tự thả GIL khi bật/tắt. Smoke đầu chỉ hook cond không thấy Python Condition dùng semaphore: FAIL được giữ. V2 ghi đúng wait40.344652ms từ`PyThread_acquire_lock_timed`, dropped0. Đây là validation công cụ, không là nguyên nhân historical delay.

| Phiên | Arm | Nonzero final | Max publish ms | Max gap ms | Max receive-age ms |
|---|---:|---:|---:|---:|---:|
| observation_01 | 1 | 11 | 22.263 | 102.763 | 136.799 |
| observation_03 | 0 | 0 | 12.684 | 86.548 | 86.879 |
| observation_04 | 0 | 0 | 12.729 | 67.077 | 152.304 |
| observation_05 | 0 | 0 | 3.021 | 57.668 | 151.653 |
| observation_06 | 0 | 0 | 11.624 | 67.272 | 150.718 |
| native_07 | 0 | 0 | 4.830 | 70.832 | 142.948 |
| native_08 | 0 | 0 | 23.777 | 60.048 | 141.397 |
| native_09 | 0 | 0 | 3.023 | 61.470 | 108.146 |

Các phiên zero-only diagnostic hoàn tất, không expiry trong các cửa sổ trước teardown đã thử; **không tái hiện315ms**. Native waits dài nhất khoảng48.3ms trong Fast DDS`WaitSetImpl::wait`, result ETIMEDOUT, phù hợp wait timeout50ms. Một số wait ngắn từ libpython cũng được ghi. Không có bằng chứng wait native>300ms, GC pause hoặc callback>300ms trong các run này. Không kết luận chúng không thể xảy ra ở run khác.

Counters call/return khớp, writer summaries complete/dropped0, native sequence liên tục. Raw syscalls, schedstat và PID/start/namespace evidence lưu riêng theo run. Không dùng số liệu của thread/process này để tính CPU-time cho process khác. Wrapper chỉ ghi operations chậm, nên không phải full instruction trace.

## Overhead và giới hạn quan sát

Microbenchmark20000 lần: empty scope control median81ns, begin/end native median205ns,p95=247ns,max46.608us. Không bao gồm JSON serialization, dladdr hay scheduling trong simulator. Sampler mean cost khoảng0.3–0.7ms/vòng; max27–96ms ở các variant, gồm chính reader bị deschedule. Chi phí active sampling có thể đáng kể trên một CPU. Không dùng khác biệt giữa các run không đồng thời để khẳng định tracing cải thiện runtime.

Instrumentation có thể thay đổi timing; chưa có reproducible failing control để làm causal A/B. Bridge event timestamp mới không thu lại vì tracing bridge đã hoàn tất ở điều tra trước; không suy ra unobserved timestamps. Root cause của run mới chỉ được định vị đến **sender timer/executor không gọi publish kịp**, cơ chế thấp hơn chưa quan sát trong failure.

## Regression và trạng thái

Production changes đã chạy full suite: first run1FAIL/429PASS do blocked-worker setup `ready.wait(8)` không xong; focused unchanged test PASS; full unchanged followup **430PASS**, một warning Matplotlib. Hai ROS package build, py_compile và diff-check đều exit0; exact commands/results tại`ai/evidence/cooperative_shutdown_validation_20261208/regression_full_followup/`. Runtime diagnostics không sửa production code sau đó. Không tăng timeout để làm test qua.

Orca notification check được thử đúng command người dùng đưa. CLI từ chối`consumer_fenced`: terminal hiện tại attested`term_e09820fe-ce71-4a85-9405-43e9b61a782a` không được đọc dưới identity`term_0f94cad5-809c-4c59-b188-2ee655bb3056`; effectsApplied=false. Không bypass fencing hoặc giả danh terminal cũ. Lỗi mailbox không được dùng làm nguyên nhân runtime.

Historical watchdog304.510ms, publish318.592ms và rclpy RuntimeError vẫn **UNRESOLVED**. Goal chưa hoàn thành. Không có runtime correction được hỗ trợ để mở post-fix10-run policy qualification; dữ liệu mới chỉ làm rõ vị trí delay và xây công cụ phân biệt native wait/runqueue khi tái hiện. Gate1 vẫn **BLOCKED**, Stage C motion/benchmark không mở rộng từ các kết quả này.


## Scheduler thực tế đã được thu, không giả PID namespace

Tiếp tục phép chẩn đoán bằng một private ftrace instance, `trace_clock=mono`, chỉ filter đúng TID supervisor. Marker do chính thread phát ra có local PID/TID34325; header marker và sched events ghi672. Snapshot`/proc/34325/task/34325/{status,stat,ns/pid}` và supervisor identity xác nhận cùng lifecycle/start_ticks/boot. Marker timestamp lệch324974ns so với timestamp trước open/write của Python; không dùng giá trị TID của run này cho run khác.

Driver xác minh user thường ghi được marker trước khi khởi chạy simulator. Chỉ bind đúng trace_marker của private instance vào một file tmp; không mở quyền các thư mục tracefs hoặc sửa constructor production. Probe đầu với tracing tắt gặp EBADF, **chưa khởi chạy Gazebo**, được bảo toàn. Probe tiếp bật trace buffer trước access check, sử dụng unbuffered os.write và thành công. Khi hoàn tất, driver disable events, unmount đúng marker riêng và remove đúng instance vừa tạo; lifecycle log xác nhận cleanup. Không chỉnh global tracing, ptrace hoặc scheduler policy.

`scheduler_01` giữ nguyên guard không arm và giữ loaded PPO worker, quan sát thêm60s sau readiness. Original result FAIL/exit1 là kết thúc diagnostic đã định trước, không đổi thành strict PASS. **1351 observed final commands đều zero,0 arm transitions,0 watchdog expiration; max receive age143.298ms.**

94481 scheduler events,33574 off-CPU segments, overrun/dropped0. Phân loại từ sched_switch prev_state và sched_wakeup: max off-CPU100.147ms; max known runqueue20.226ms; max known sleeping/blocked100.127ms, tính trên toàn captured lifecycle gồm cleanup. Các max không nhất thiết cùng segment, không cộng chúng. `R` được coi runnable; `S/D` chỉ tách blocked và runnable khi có wakeup tương ứng; missing wakeup giữ unknown. Không diễn giải mọi futex thành DDS mutex hoặc GIL.

Actual publish max5.619ms, max gap65.936ms, native spin scope max51.995ms, native wait max46.577ms. Không tái hiện315ms trong cửa sổ này. Kernel scheduling đã **OBSERVED cho đúng actual supervisor**, giúp loại lỗi mapping của phép chẩn đoán cũ; không chứng minh scheduling đã gây historical failure.

Raw: `scheduler_capture2/{mapping.json,scheduler.trace,per_cpu_stats.txt,offcpu_segments.csv,publish_gap_segments.json,analysis.json,lifecycle.jsonl}`, `scheduler_01/`; scripts`capture_scheduler2.py`, `analyze_scheduler.py`, `observe_scheduler_prearm.py`, `scheduler_diagnostic/sitecustomize.py`. Parser invocation user thường bị PermissionError khi tạo analysis trong root-owned capture dir; chạy lại parser dưới root sau capture thành công, không chạy lại simulator. Không coi lỗi export quyền file là runtime fault.

Ftrace không mất record trong run này; baseline tương đương không tracing chưa tái hiện failure nên vẫn không định lượng đầy đủ observer effect. Source runtime production khớp16 fingerprints của cả10zero runs sau tất cả chẩn đoán. Kết luận gate vẫn BLOCKED và root cause vẫn UNRESOLVED.


## Git và bảo toàn

Branch `feat/gazebo-policy-adapter`; HEAD `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`; main vẫn `063012aa6fc618045ee6b0875ef1aaf56db14306`. Snapshot cuối: **19 tracked modified,226 untracked entries ở chế độ git status normal,0 staged**. Exact listing: `ai/evidence/runtime_prearm_stall_20261208/git_status_final.txt`; diff stat: `git_diff_stat_final.txt`; tracked patch và source snapshots/SHA manifests được giữ. Core dump untracked có từ trước được bảo toàn, không thêm vào commit. Không commit, push, merge, đổi main hoặc sửa Overleaf/checkpoints.


## Kết quả cuối chuỗi startup có scheduler và bằng chứng GIL mới

10 phiên `scheduler_startup_01..10` hoàn tất đúng guard cấm arm, tổng4598 observed final commands đều zero,0arm,0expiry,0traceoverrun. Đây là **10 diagnostic windows, không phải10 strict arm preflights**; không cộng với qualification zero-only trước đó và không coi là post-fix acceptance vì không sửa runtime.

| Startup diagnostic | Zero final | Max gap ms | Max runnable wait ms |
|---|---:|---:|---:|
| scheduler_startup_01 | 461 | 64.840 | 6.348 |
| scheduler_startup_02 | 459 | 63.524 | 6.599 |
| scheduler_startup_03 | 459 | 54.550 | 13.892 |
| scheduler_startup_04 | 436 | 70.879 | 8.587 |
| scheduler_startup_05 | 488 | 85.201 | 9.199 |
| scheduler_startup_06 | 463 | 61.870 | 6.946 |
| scheduler_startup_07 | 486 | 80.447 | 11.617 |
| scheduler_startup_08 | 435 | 61.955 | 8.523 |
| scheduler_startup_09 | 466 | 76.219 | 9.500 |
| scheduler_startup_10 | 445 | 187.056 | 56.547 |

Startup10 đo được một gap đáng phân tích dù chưa vượt300ms:

- Publisher19 return29945429223591ns → publisher20 call29945616279183ns: **187.055592ms**.
- Native spin29945434197543→29945616442395ns; CPU14.595032ms.
- Một `pthread_cond_timedwait` từ CPython bắt đầu29945442745007ns, elapsed**165.651163ms**, mutex**11838088**, caller absolute6274355 (module_offset2080051).
- Ftrace của đúng kernelTID5075 (local38513), đoạn29945442752000→29945608362000ns: stateS/blocked**109.063ms**, wakeup tại29945551815000ns, sau đó runnable chờCPU**56.547ms**.
- Tổng off-CPU overlap trong publish gap168.427ms. Không gọi toàn bộ gap là DDS publish blocking hoặc thuần CPU scheduling.

Đã đọc installed Python3.12 headers, disassemble caller và build helper chỉ đọc layout (không patch interpreter). `/usr/bin/python3.12` là ELF EXEC; SHA256`6aadb2fdb67d93edade833a074619e6be6b060d25ef47b0cebb6f0aa952bd410`. Main interpreter GIL mutex là11838088; switch_mutex11838176 khác. Helper trong actual process tiếp theo xác nhận cùng addresses. Caller nằm ngay sau call`pthread_cond_timedwait`; đây là **GIL acquire-condition wait**, không phải switch_mutex hoặc Fast DDS mutex. Raw`gil_identity.json`,`gil_identity.c`, disassembly có thể tái lập; native event và scheduler segments trong`scheduler_startup_10_capture/`.

**Xác nhận được cơ chế của gap187ms:** main thread ở GIL condition wait, sau wakeup còn chờCPU. Chưa biết thread giữ GIL trong chính khoảng165ms, tại sao wait kéo dài, và deadline/clock của condwait lúc đó. Không gọi GIL giữ liên tục109ms chỉ từ scheduler state hoặc suy ra mutex owner từ địa chỉ. Không dùng cơ chế này để quy kết historical304.510ms/318.592ms hoặc prearm311.737ms vì các lượt đó thiếu capture tương ứng.

## Đọc owner GIL không dừng tiến trình

Đã thêm diagnostic helper layoutV2 và read-only `/proc/PID/mem` sampler; double-read `(locked,last_holder,switch_number)` trước/sau khi đọc native_thread_id. Kiểm tra boot/start_ticks; không ptrace-stop, không thay global permission/policy. Controlled offline fixture giữ GIL trên thread38779:65 samples nhất quán nhận đúng thread, child exit0. `gil_owner_fixture/result.json` là validation công cụ, không là validation ROS.

Trong actual zero-only `gil_01`, native GIL identity được process tự ghi; role main39115, writer39131, Gazebo clock callback39142, topology reader39147.27202 raw snapshots; mean sampler cost340028ns/max16.879ms. Có hai snapshot native_tid0, bị loại khỏi attribution; double-read không biến snapshot thành bằng chứng continuous ownership.

Trong67 GIL waits>=2ms, max22.363385ms, có45 owner observations nhất quán: clock callback28, writer13, main4 (mẫu rơi vào phần biên wait/return). Đây là observed involvement của các Python threads, **không xác định owner của165ms ở run khác**. Không thấy wait>300ms hay expiry. Actual run có1334 final commands zero,0arm, maxlease133.940ms; scheduler overruns0 và private instance cleanup hoàn tất. Raw`gil_capture/{owner_analysis.json,gil_owner_samples.jsonl,gil_sampler_summary.json,analysis.json}` và`gil_01/`.

Chưa thay runtime/GIL, executor hoặc QoS. Hướng đo tiếp đã rõ: cần deadline/clock và actual owner khi long GIL wait tái hiện; chỉ khi đó mới chọn thay đổi tránh đúng contention. Không có evidence-supported runtime correction trong lượt này. **Gate1/B1b vẫn BLOCKED; SAC/long navigation/benchmark tiếp tục NOT RUN.** Shutdown block đã được giải quyết riêng bằng10/10 qualification, không đổi nhãn các FAIL khác.
