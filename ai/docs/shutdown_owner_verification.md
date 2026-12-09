# Xác minh shutdown owner và native signal của RSP

## Kết luận hiện tại

**Bản sửa harness loại bỏ đường gửi SIGINT trùng lặp: PASS ở unit tests, native RSP fixture và một strict zero-only integration. Gate 1 chưa được mở; qualification 10/10 chưa thực hiện trên bản sửa này.** Không gán nguyên nhân hồi tố cho historical RSP exit -2, Gazebo hang/code 2, watchdog age 304,510 ms hoặc publish latency 318,592 ms; tất cả vẫn UNRESOLVED.

Đây là phần tiếp tục Stage B1b. User yêu cầu tiếp tục làm và discuss với ChatGPT. Review qua Chrome chấp thuận kỹ thuật có điều kiện: xác minh shutdown target, giữ independent GNU timeout, kiểm thử negative identity, native signal delivery rồi một integration zero-only. Không thay đổi robot command path, supervisor logic, 300 ms watchdog, 0,85 s stop acceptance, acceleration limits, checkpoint hoặc Overleaf.

## Phục hồi công cụ theo reuse-first

Không tìm thấy strace/gdb trong PATH hoặc audit_sandbox, sudo -n yêu cầu password. Đã dùng apt-get download strace=6.8-0ubuntu2 và dpkg-deb -x dưới /home/nvviet05/robot_aplus_ws/audit_sandbox/diagnostic_tools/strace. Không cài system package, không xin root hoặc sửa ptrace_scope=1. Binary và .deb nằm ngoài repo; hash và exact method trong ai/evidence/rsp_signal_diagnosis/tool_recovery.json, tool_download.log.

User-level strace --daemonize=session -f quan sát tracee từ lúc exec, tracer ở SID/PGID khác group nhận SIGINT. Positive control xác minh sender PID biết trước, custom handler và restoration SIG_DFL, hai SIGINT delivery rồi exit -2. Native PID trong trace khớp actual process PID từ /proc/runtime; CLONE_THREAD ánh xạ thêm các TID thuộc RSP. Không dùng các ID này để match với kernel/ftrace namespace khác hoặc process của phiên khác.

Strace -ttt ghi epoch/realtime riêng. CLOCK_MONOTONIC trong harness/launch dùng elapsed lifecycle. Không trừ strace realtime với monotonic để tính latency. Initial control/baseline có --kill-on-exit guard nhưng guard không trigger; proof sau bản sửa bỏ flag này. Không có syscall/delay injection. Ptrace làm thay đổi scheduling; các run traced không phải performance baseline hoặc stop-latency acceptance.

## Native RSP trước sửa

Fixture actual robot_state_publisher chỉ publish TF, minimal URDF một base_link, ROS LOCALHOST domains 154/155; không Gazebo, supervisor, arm hoặc velocity publishers. Cùng GNU timeout -k 6s -s INT 90s và public launch start/shutdown/exit events.

| Trường hợp | SIGINT delivery vào RSP/TID | Exit |
|---|---|---:|
| Gửi riêng CLI leader 443 | RSP 458 nhận từ CLI 443 một lần | 0 |
| Gửi group 474 | RSP 496/TID 500 nhận từ harness 422, timeout 474 và CLI 490 | 0 |

Native logs ghi các lần rt_sigaction đăng ký custom SIGINT handler rồi restore SIG_DFL khi teardown; group case ba deliveries đều trước restoration trong phiên này. Không tái hiện exit -2. Đã chứng minh một stop request của harness có ba đường delivery; chưa chứng minh ba delivery gây historical failure.

Raw: rsp_leader/native.log, rsp_group/native.log, processes_before.json, launch_events.jsonl và signal_analysis.json. Lifecycle hoàn tất, group rỗng và tracer thoát trong hai fixture.

## Correction nhỏ trong harness

verify_gazebo_command_path.process nhận optional shutdown_command. Các launch calls hiện tại của verify_policy_navigation.py và zero-command probe khai báo ROS CLI dự kiến. Hàm _signal_shutdown chỉ gửi graceful SIGINT khi tìm đúng một child trực tiếp của wrapper đã tạo:

- Boot ID và wrapper start_ticks còn khớp.
- PPID, PGID/SID, liveness và command prefix đúng trong group riêng của probe.
- /proc/PID/exe khớp executable hoặc interpreter của script dự kiến.
- Mở pidfd và đọc lại identity/command trước pidfd_send_signal; thay đổi start time, parent, session hoặc executable khiến từ chối.

Graceful SIGINT chỉ gửi đến verified ROS Launch CLI. CLI chịu trách nhiệm forwarding tới child. GNU timeout không nhận stop signal từ harness và giữ nguyên deadline cùng independent group-kill fallback. Không dùng --foreground và không thay deadline/kill-after. Nếu owner không xác minh được hoặc ambiguous, ghi shutdown_owner_unverified, không gửi signal vào PID suy đoán; grace 7 s và group SIGKILL fallback hiện hữu vẫn ghi rõ forced FAIL.

Các subprocess không opt-in shutdown_command giữ behavior cũ để tương thích. Chưa chuyển các moving/reset harness khác sang opt-in trong lượt này; không coi chúng đã được xác minh với protocol mới. Source change thuộc harness, không thuộc rclpy/rclcpp, bridge hoặc watchdog/controller.

## Unit, native proof và independent fallback

11 targeted finalization/identity tests PASS, gồm graceful forwarding, forced cleanup, leader exit khi child còn sống, unknown/ambiguous owner rejection và fault injection wrong boot/parent/session/start_time. Khi identity invalid, pidfd_send_signal không được gọi. Raw shutdown_identity_tests.log/exit.

Native proof cuối trên source có kiểm exe/start_ticks (rsp_verified_owner): harness 468 gửi SIGINT tới CLI 487; RSP 502 nhận đúng một SIGINT từ 487; timeout 482 không nhận SIGINT. RSP/CLI/wrapper exit 0, group rỗng, tracer thoát. rt_sigaction/disposition, wait4/waitid/sigprocmask được capture. Không đo latency baseline dưới ptrace.

Fault fixture timeout_fallback không gọi helper stop: GNU timeout tự phát SIGINT, sau kill-after 6 s gọi kill(0,SIGKILL), kết thúc -9 và group rỗng. Tổng thời gian 7,023 s với deadline 1 s chỉ dành riêng fault fixture; production preflight deadline 90 s và kill-after 6 s không thay đổi. Đây là expected destructive shutdown của dummy processes, không phải clean-exit PASS của Gazebo.

## Một integration zero-only trên cấu hình thật

Giữ simulation.launch.py nominal, world motion_safety_fixture, gui=false/headless-rendering, isolated scan bridge và diagnostic command bridge overlay có sẵn. Không strace/public-event wrapper trong integration để tránh ptrace overhead. Một explicit arm, zero-only window 1 s, correlated stop. Không worker PPO/SAC hoặc candidate commands.

Lần gọi đầu zero_preflight exit 1 ở configuration guard vì script chuẩn bị đặt sai GZ_PARTITION prefix. Không tạo ROS node hoặc Gazebo, chỉ resource sampler đã được thu dọn. Đây là lỗi cấu hình script của Codex, không phải runtime safety failure. Giữ nguyên raw FAIL và manifest. Đã sửa prefix đúng robot_aplus_qualification_ mà không đổi source guard; lưu script/manifest configured riêng. Không retry một runtime failure và không thay tiêu chí.

Invocation thực chạy ở zero_preflight_configured, domain 159, partition robot_aplus_qualification_shutdown_owner_zero_preflight_configured. Source/binary/config/validator hashes được chốt trước run và recheck sau run không đổi. Harness exit 0 và independent strict validator exit 0. Validator sao từ contract frozen trước, chỉ thêm yêu cầu một verified shutdown_owner receipt và cấm shutdown_owner_unverified, không nới tiêu chí clean exit/drop count.

| Quan sát | Kết quả |
|---|---:|
| Supervisor PID / start_ticks | 661 / 2004181 |
| Owner GID | 010ffb469502ced50000000000001a03 |
| Metadata ổn định | 100,730 ms |
| Source watchdog status age tại arm | 18,596 ms |
| Epoch | 0 |
| Explicit arm | Một lần, accepted |
| Zero-only observation | 1,001914 s |
| Max receive/lease age | 128,815 ms < 300 ms |
| Watchdog expiration trước stop | Không ghi nhận |
| Bridge callback / watchdog receive | 425 / 121 |
| Final nonzero commands | 0 |
| Correlated stop | PASS |
| Python/watchdog summaries | Completed/joined, dropped=0 |
| Gazebo và các child processes | Clean exit, không process has died |
| Wrapper và group cleanup | Exit 0, group rỗng, không forced kill |
| Validator | PASS |

Không dùng zero-only kết quả để tuyên bố moving-stop hoặc điều hướng goal thành công. Một integration PASS chưa thay thế qualification 10/10. Config FAIL cũ, failed qualification và historical traces đều giữ nguyên.

## Hồi quy và trạng thái Git

Current code: 168 pytest PASS (một matplotlib warning), robot_aplus_description và robot_aplus_simulation build PASS; py_compile và git diff --check exit 0. Exact commands/logs: regression.sh, regression.exit, pytest.log, colcon.log trong ai/evidence/rsp_signal_diagnosis. Input hashes và binary hashes: zero_integration_inputs_configured.json; recheck PASS trong zero_integration_input_check.json.

- PASS: xác minh native sender/disposition trong các phiên mới; loại bỏ redundant graceful delivery; negative identity tests và independent fallback; strict zero-only integration; regression.
- FAIL được giữ: configuration guard invocation đầu; mọi historical failure và strict child clean-exit của probe 02 trước sửa.
- BLOCKED cho motion: Gate 1 cho tới review và qualification/current reset/re-arm/moving-stop prerequisites cần thiết.
- NOT RUN: qualification 10 lượt trên bản sửa, current reset/re-arm, moving-stop hoặc PPO/SAC motion, training/benchmark.

HEAD giữ 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158, branch feat/gazebo-policy-adapter; working tree có source/evidence chưa commit. Không push/merge/main/Overleaf/historical checkpoint changes. Exact status và diff được lưu cùng evidence trước kết thúc review. Mục tiêu bản sửa được nghiệm thu là elimination of measured redundant shutdown delivery, không phải historical root-cause resolution.
