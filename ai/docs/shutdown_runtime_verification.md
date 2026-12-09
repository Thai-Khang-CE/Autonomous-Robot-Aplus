# Xác minh runtime shutdown bằng probe không có lệnh vận tốc

## Kết luận Stage B1b

**Gate 1 BLOCKED.** Sau khi user yêu cầu tiếp tục discuss và làm tiếp, đã trao đổi thiết kế probe với ChatGPT trong Chrome và thực hiện bootstrap offline cùng hai probe lifecycle riêng, không phải qualification hoặc preflight. Không có supervisor, arm, candidate hoặc publisher /cmd_vel. Không tạo stage mới.

Có bằng chứng Gazebo/watchdog và group cleanup hoàn tất trong hai probe. Probe thứ hai ghi đầy đủ public launch events, đồng thời phát hiện robot_state_publisher exit -2 sau shutdown. Wrapper exit 0 không đủ đạt tiêu chí strict lifecycle hiện hữu. Đã dừng thêm Gazebo sau phát hiện này, không mở qualification mới hoặc motion.

Không sửa production source, binary, QoS, watchdog, arming hoặc ROS distribution trong lượt này. Các thay đổi mới chỉ là diagnostic scripts/raw evidence và tài liệu. Ngưỡng 300 ms watchdog và 0,85 s emergency-stop giữ nguyên. Bản sửa group cleanup từ lượt trước được dùng nguyên trạng.

## Môi trường và bảo toàn

Repo /home/nvviet05/robot_aplus_ws/repo, branch feat/gazebo-policy-adapter, HEAD 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158. Tất cả modified/untracked files, previous run_01 PASS, run_02 FAIL, run_03–10 NOT RUN và manifest e7903685f302a494e0392f056960a7f93f819fccde5b20b57bd63e52b78bd1a5 được giữ nguyên. Không nối tiếp failed attempt.

Dùng lại /usr/bin/python3 3.12.3, existing audit_sandbox dependency environment, /opt/ros/jazzy/setup.bash, install/setup.bash và bridge_diagnostic/install/local_setup.bash. Không cài hoặc tạo lại môi trường. WSL boot ea28c212-0d30-44cc-b9fd-3ed571f00fdf được ghi trong Python, helper và launch event traces. CLOCK_MONOTONIC ns dùng cho elapsed lifecycle; ROS simulation stamps nằm riêng trong clock.json và scan_timing.json. Không tính latency từ hai domain khác nhau.

GDB và strace không có trong PATH; native Gazebo stacks không thu được. Không cài công cụ mới cho probe này, không suy ra native deadlock từ wchan hoặc last log line. Không có CodeGraph index trong repo.

## Bootstrap và quan sát

Diagnostic ros_entry_trace.py chạy installed ROS executable bằng runpy, giữ argv và re-raise mọi exit/exception. Help smoke exit 0, actual dummy launch signal fixture PASS. So sánh direct ROS entrypoint và bootstrap trên cùng dummy fixture cho exit 0, cùng số SIGINT, có summary. Điều này chỉ xác minh observed graceful behavior, không chứng minh timing equivalence trong mọi workload.

Probe 01 dùng sys.settrace để ghi selected launch exceptions/returns. Có entry, KeyboardInterrupt ở LaunchService.run, SystemExit(0), atexit, nhưng không có launch_transition dù launch log ghi shutdown. Vì vậy đánh giá **Python internal-transition observability PARTIAL**. Không khẳng định nguyên nhân thiếu mốc hoặc trace bị disable từ dữ liệu đó.

Bản v2 dùng ros_entry_trace_v2.py chỉ ghi entry/exit, không settrace hoặc sửa SIGINT handler. diagnostic.launch.py đăng ký các public OnShutdown, OnProcessStart, OnProcessExit rồi include nguyên installed simulation.launch.py. Không sửa file ROS hoặc launch production. Offline direct-vs-bootstrap v2 PASS, ghi được shutdown event và child exit 0. Mỗi record gồm mono ns, boot/PID/TID, process PID/name, reason và return code khi có.

Diagnostic event hooks có chi phí I/O/fsync tại lifecycle events. Chưa có benchmark overhead hoặc native scheduler trace; không coi đây là run nominal qualification, không dùng thời gian của probe để đánh giá safety stop hoặc historical runtime latency.

## Hai probe thực chạy

Lệnh exact: run_probe.sh và run_probe_v2.sh trong ai/evidence/shutdown_runtime_diagnosis. Cả hai có external timeout 70 s; bên trong giữ timeout -k 6s -s INT 90s và group cleanup grace 7 s. Process được tạo thành session/group riêng, có assertion PGID=SID=child.pid và khác process group của harness; chỉ group do probe tạo được signal.

Nominal world motion_safety_fixture, gui=false/headless-rendering, isolated_scan_bridge=true. Probe 01 domain 151/partition robot_aplus_shutdown_runtime_diagnosis_01; probe 02 domain 152/partition ..._02. Chờ clock, scan và watchdog status rồi quan sát 1 s không lệnh. Không xác minh arm/TF authorization, không re-arm hoặc policy.

| Hạng mục | Probe 01 | Probe 02 |
|---|---:|---:|
| ROS /clock publisher tại readiness | 1 | 1 |
| /cmd_vel publisher | 0 | 0 |
| /cmd_vel_policy publisher | 0 | 0 |
| Final velocity messages nhận được | 0 | 0 |
| Watchdog status | awaiting_command | awaiting_command |
| wheel_targets_zero=false trong status | 0 | 0 |
| Clock samples | 1043 | 1151 |
| Scan samples | 11 | 12 |
| Watchdog status samples | 61 | 62 |
| CLI/timeout exit | 0 | 0 |
| Gazebo exit | 0 theo launch log | 0 theo ProcessExited và log |
| Watchdog writer_joined/dropped | true / 0 | true / 0 |
| Forced SIGKILL | Không | Không |
| Group members cuối | Rỗng | Rỗng |
| Lifecycle observability | PARTIAL | PASS cho public events |
| Tất cả process con clean exit | Theo log, không lỗi | FAIL: robot_state_publisher -2 |

Không có lease-refresh hoặc moving-stop measurement: watchdog chưa nhận command và chưa arm. Không suy ra actual velocity stop từ các số liệu này. Không tính hai probe như run của chuỗi 10 qualification.

## Timeline probe 02

Tất cả mốc cùng CLOCK_MONOTONIC và boot. Helper PID/group 444, CLI PID 445, Gazebo 459, robot_state_publisher 460, bridge 461/463, create 462. Public events ghi đủ 5 process_started và 5 process_exited; create đã exit 0 trước shutdown.

| Event | Monotonic s | Từ helper SIGINT |
|---|---:|---:|
| Helper signal_sent | 16243,171747553 | 0 |
| Launch OnShutdown reason ctrl-c (SIGINT) | 16243,176650379 | 4,903 ms |
| robot_state_publisher ProcessExited -2 | 16243,194429355 | 22,682 ms |
| Gazebo ProcessExited 0 | 16243,244592027 | 72,844 ms |
| Bridge 461 exit 0 | 16243,284610758 | 112,863 ms |
| Bridge 463 exit 0 | 16243,295079115 | 123,332 ms |
| CLI SystemExit 0 | 16243,303570031 | 131,822 ms |
| Helper cleanup group rỗng | 16243,395863269 | 224,116 ms |

Gazebo hoàn tất trước CLI exit trong probe này; không có bằng chứng premature CLI exit hoặc Gazebo shutdown hang của run cũ tái diễn. Không giải thích được code 2 hoặc Gazebo mắc ở SensorsPrivate::Stop trong historical run.

robot_state_publisher -2 là signal termination sau explicit teardown, không phải in-arm watchdog fault hay robot motion failure. Tuy nhiên strict contract đã freeze cấm process has died và yêu cầu clean exit; launch.log có đúng ERROR process has died, do đó strict acceptance vẫn FAIL. Không đổi tiêu chí để đưa kết quả này thành PASS.

probe_v2.py summary.json báo PASS theo phạm vi wrapper/Gazebo/summary/group cleanup mà script kiểm tra; nó không kiểm return code từng process con. Đã giữ nguyên raw summary và ghi gazebo_shutdown_02/independent_review.json phân biệt harness PASS, lifecycle events observable, Gazebo shutdown PASS và strict all-child clean-exit FAIL. Không chạy lại để thay thế failure.

Multiple SIGINT paths là giả thuyết từ log và dummy evidence trước, chưa có signal-sender/native evidence xác lập tại process 460; không tự đổi signal target/timeout hoặc patch robot_state_publisher. Nguyên nhân -2 còn UNRESOLVED trong probe này.

## Hồi quy và Gate 1

Current run: 161 pytest PASS, một matplotlib Axes3D warning; robot_aplus_description và robot_aplus_simulation build PASS; py_compile production/diagnostic Python và git diff --check exit 0. Exact commands/exit: ai/evidence/shutdown_runtime_diagnosis/regression.sh, regression.exit, pytest.log, colcon.log và bootstrap.exit.

- PASS: bootstrap fixtures, public lifecycle event observability, observed no-command isolation, actual watchdog finalization và group cleanup trong hai probe; current regression.
- FAIL: strict all-child clean-exit probe 02 do robot_state_publisher -2. Frozen qualification cũ vẫn run_02 FAIL, không sửa nhãn.
- BLOCKED: Gate 1 và 10/10 qualification; historical 304,510 ms expiration, 318,592 ms publish và code 2/Gazebo hang cũ vẫn UNRESOLVED.
- NOT RUN: thêm Gazebo sau failure mới, qualification mới, current reset/re-arm, moving-stop/SAC/PPO navigation/training/benchmark.

Raw command/topic/clock/scan/status/entry/process/lifecycle logs ở ai/evidence/shutdown_runtime_diagnosis/gazebo_shutdown_01 và gazebo_shutdown_02. raw_manifest.json bảo toàn raw đã thu; final_process_audit.json xác nhận không còn process thuộc hai partition đang chạy. Exact Git status và toàn bộ tracked diff được lưu cùng evidence. Working tree vẫn uncommitted, không push/merge/main/Overleaf/checkpoint changes.

Bước nhỏ tiếp theo được đề xuất cho review là offline signal-delivery fixture với process lifecycle độc lập, nhằm xác định vì sao child nhận signal termination. Chưa có căn cứ để sửa command path, QoS hoặc acceleration limits. Gate 1 chưa sẵn sàng cho motion hoặc qualification tiếp theo.


## Offline signal-delivery fixture sau review

Đã thực hiện verify_signal_delivery.py, không Gazebo hoặc ROS robot nodes. Cùng timeout -k 6s -s INT 90s và public launch events; case target=leader gửi đúng một SIGINT đến actual CLI PID đã kiểm PPID/PGID/start_ticks, target=group gửi đúng một killpg request đến group fixture. Không đổi signal target production. Dummy mode handled có handler ghi entry và exit 0 sau 100 ms; mode default đặt SIG_DFL rõ ràng để đối chiếu signal termination.

| Case | Wrapper exit | Child exit | Handler entries | Child summary | Kết quả fixture |
|---|---:|---:|---:|---|---|
| leader_handled | 0 | 0 | 1 | Có | PASS |
| group_handled | 0 | 0 | 3 | Có | PASS |
| leader_default | 0 | -2 | 0 | Không | PASS expected signal termination |
| group_default | 0 | -2 | 0 | Không | PASS expected signal termination |

Cả bốn case có OnShutdown/OnProcessExit đúng kỳ vọng, group cuối rỗng, không cần escalation. Signal sender/kernel siginfo không thu được; ba handler entries không được gán chính xác cho ba tầng forwarding. Đây là kiểm chứng causal trong fixture: handler mode được đặt rõ ràng và thay đổi kết quả exit. Một yêu cầu SIGINT đến launch leader đủ dẫn đến child SIG_DFL exit -2; do đó không cần giả thuyết multiple SIGINT để tạo kiểu exit này. Nó chưa xác lập actual handler state hoặc nguồn signal của robot_state_publisher trong probe 02.

Lệnh source /opt/ros/jazzy/setup.bash; python3 ai/evidence/shutdown_runtime_diagnosis/verify_signal_delivery.py. Exit 0 được ghi trong signal_delivery.exit; raw và summary trong signal_delivery/. py_compile các script mới và git diff --check exit 0. Full regression 161 pytest và hai builds ở lượt trước vẫn áp dụng cho production code không thay đổi; không chạy lặp lại toàn suite sau chỉ thêm fixture evidence. Historical/default runner FAIL của lượt trước và strict probe 02 FAIL giữ nguyên.

Gate 1 tiếp tục BLOCKED. Chưa có căn cứ sửa production signal target, timeout hoặc contract. Không thêm Gazebo, qualification, re-arm hoặc motion sau failure probe 02. Bước cần xác định tiếp là actual signal/handler lifecycle của robot_state_publisher nếu có review cho phép probe mới; không suy rộng kết quả dummy thành root-cause fix của historical failure.


## Review cuối qua Chrome

Đã gửi kết quả bốn signal fixtures và đọc phản hồi ChatGPT. Review đồng ý offline fixtures PASS nhưng không chứng minh actual RSP signal/handler lifecycle; probe 02 strict clean-exit FAIL và Gate 1 BLOCKED giữ nguyên. Không có căn cứ sửa production signal target hoặc timeout. Đã khép focused offline review, chưa mở qualification hoặc motion. Phản hồi là review tham khảo, không thay thế bằng chứng và authorization của user.


## Bản sửa single shutdown owner được xác minh

Xem shutdown_owner_verification.md và ai/evidence/rsp_signal_diagnosis. Native actual RSP chứng minh group SIGINT tạo ba đường delivery (harness, timeout, ROS CLI), trong khi leader chỉ có một. Đã sửa harness để pidfd_send_signal đến verified CLI child, giữ GNU timeout/group fallback và mọi safety limits. 168 pytest, hai ROS builds, native single-delivery proof và independent fallback PASS. Một strict zero-only integration trên cấu hình thật PASS, lease age lớn nhất tại receive 128,815 ms; all commands zero, correlated stop, trace drop0 và all child clean exit. Lỗi cấu hình prefix ban đầu được giữ riêng, rejected trước ROS/Gazebo; không có runtime retry. Historical failures vẫn UNRESOLVED. Chưa có qualification 10/10 hoặc motion trên bản sửa ở thời điểm review này.


## RuntimeError và run teardown mới — 2026-12-06

Trace mới ai/evidence/supervisor_candidate_recovery/take-22100.jsonl xác định subscription /tf (tf2_msgs/TFMessage) trong worker PID/TID 22100. SIGINT được gửi 72,946 microsecond sau khi native take_message bắt đầu; RuntimeError xảy ra 613,526 microsecond sau SIGINT, cùng CLOCK_MONOTONIC và boot ID. Điều này hỗ trợ mạnh race shutdown-signal/take trong diagnostic reproduction, nhưng không có kernel/native stack để khẳng định cơ chế pybind bên trong.

Cooperative shutdown thay handler rclpy mặc định bằng Event handler và shutdown sau khi spin_once trả về. Ba worker readiness runs hiện tại thoát mã 0, không arm và không tái hiện take exception. Strict zero-only runs zero_cooperative_01, zero_postfix_02/03 có final commands zero, lease gaps dưới 300 ms và clean shutdown. zero_postfix_04 pass preflight assertions nhưng Gazebo gz-1 không thoát sau SIGINT rồi SIGTERM trong thời gian grace; wrapper gửi SIGKILL và không có summary cuối watchdog. Đây là blocker lifecycle mới/chưa rõ nguyên nhân, không được gộp với RuntimeError đã remediation hoặc historical 304,510/318,592 ms.

Lượt hiện hành có 3 strict preflight clean PASS; lượt 4 safety preflight PASS nhưng completion/instrumentation FAIL/INCOMPLETE, nên dừng và không tính thành 10/10. 192 pytest, 2 ROS builds, py_compile, git diff --check PASS. Raw logs tại ai/evidence/supervisor_candidate_recovery/. Không có chuyển động, push/merge/commit hoặc sửa Overleaf.

## Chẩn đoán shutdown zero-only duy nhất — 2026-12-06

Một actual simulation đã chạy đúng một lần tại ai/evidence/supervisor_candidate_recovery/zero_shutdown_diag_01/simulation_run_01. Hai invocation lỗi trước đó dừng trước ROS/Gazebo; chi tiết được giữ tại setup_attempts.md.

Cấu hình: Ubuntu 24.04 / WSL boot ea28c212-0d30-44cc-b9fd-3ed571f00fdf, Python 3.12.3, ROS Jazzy, Gazebo Harmonic 8.15.0, rmw_fastrtps_cpp, ROS_DOMAIN_ID=203, partition robot_aplus_qualification_shutdown_diag_01, discovery LOCALHOST, world motion_safety_fixture. External harness timeout 120 s, launch timeout 90 s, shutdown grace 7 s. Không có policy worker/candidate/nonzero command.

Plugin thực tế trong Gazebo PID 31369 được xác nhận qua /proc maps; hash 520ce83d922809871fd310513f133635a03364d169e6e356660a1e38a5254fcb trùng expected. Supervisor PID 31516 ghi runtime path ai/src/robot_aplus_rl/ros_shutdown.py, hash 816f92258f6435f975b59d7e81a834a3845c7eceee3c082dfaf0b41377f00d97; hash supervisor source 4bbc42307ceb93e92fac1c22fb8c41c9502023656deac87cb14a266df6051c7d.

Preflight PASS, exit 0; scan 360 rays, clock epoch 0, sim time 6.952 s tại pre-stop. Owner tại gate là command_safety_supervisor; GID 010ffb461c7b55220000000000001a03 khớp process identity. Có metadata _NODE_NAME_UNKNOWN_ thoáng qua trong discovery nhưng không được chấp nhận; tại gate tên và GID hợp lệ, ổn định.

Arm tường minh accepted; zero observation 1.001607 s. Supervisor ghi 488 cặp publish call/return, linear-x/angular-z đều 0. Watchdog ghi 126 receive/126 refresh, max command age 120.766 ms (<300 ms), 718 status, không expiry và không wheel_targets_zero=false. CSV ghi 68 final /cmd_vel rows, tất cả zero. Stop event preflight-31296: trigger 71560.266301709 s, downstream receipt 71560.266947 s, ACK 71560.267638437 s; trigger-to-receipt 0.645291 ms. Status xác nhận emergency_stop, wheel_targets_zero=true.

Lifecycle dùng CLOCK_MONOTONIC và cùng boot ID. Harness 31316 gửi đúng một SIGINT tới launch CLI PID 31317. Grace bắt đầu 71565731734396 ns; launch wait return 71565940960381 ns, tức 209.226 ms; cleanup xong 71565949974918 ns. Exit 0, group rỗng, không escalation/SIGKILL. Watchdog marker đủ sequence 1–14: destructor entry; StopTrace request; writer stop/exit/join; summary write; StopTrace return; marker cuối plugin_destructor_body_pre_close. StopTrace 0.616 ms, writer join 0.263 ms, summary write 0.252 ms. Watchdog summary sequence 254, dropped 0, writer_joined=true. Supervisor summary 2259 events, dropped 0, completed=true. Không có marker errors.

Kết quả này xác nhận instrumentation hoạt động và shutdown của lượt này sạch; stall historical zero_postfix_04 không tái hiện nhưng root cause vẫn UNRESOLVED. Không tính lượt này vào qualification, không sửa safety thresholds. Gate 1 vẫn BLOCKED; SAC/PPO motion NOT RUN. Watchdog 300 ms và stop threshold 0.85 s không đổi; đây không phải moving-stop test.

Regression trước diagnostic: pytest exit 0 với 192 progress dots; warning ABI NumPy/OpenCV và Matplotlib Axes3D được giữ trong log. Hai package colcon build, py_compile và git diff --check exit 0. Raw data và diagnostic_summary.json nằm trong thư mục run.
