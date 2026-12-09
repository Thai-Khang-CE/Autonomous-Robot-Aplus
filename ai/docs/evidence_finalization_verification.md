# Xác minh finalization và qualification zero-only mới

## Quyết định hiện tại

**Gate 1 BLOCKED.** Attempt mới có run_01 PASS, run_02 FAIL acceptance/lifecycle và run_03–10 NOT RUN. Đã dừng ngay tại failure, không retry và không chạy chuyển động. Không ghép các attempt hoặc fixture riêng để tạo 10/10 PASS.

Đây là báo cáo tiếp tục Stage B1b, không tạo stage mới. Historical expiration 304,510 ms và publish latency 318,592 ms tiếp tục UNRESOLVED. Ngưỡng watchdog 300 ms, emergency-stop 0,85 s không đổi. Việc quan sát zero không phải phép thử moving-stop.

## Sửa evidence finalization trước attempt mới

Sau khi giữ nguyên attempt cũ ở ai/evidence/prearm_qualification, đã bổ sung receipt cho subprocess signal/wait/group membership trong verify_gazebo_command_path.py, drain/join và summary cho Python command_trace, cùng summary cho watchdog C++ khi destructor hoàn tất. Không đổi command interface, QoS, supervisor control semantics hoặc watchdog limits.

Fixture độc lập ai/evidence/evidence_finalization/strict PASS với max lease age 133,855 ms, một explicit arm, zero-only window 1,003378 s, correlated stop, Python/watchdog summaries dropped=0, Gazebo clean exit và không còn process trong group. Đây là phép xác minh instrumentation riêng, không phải một trong 10 lượt qualification.

Ba offline tests và full regression trước qualification: 160 pytest PASS, hai package build PASS, py_compile/diff check PASS. Lệnh và exit nằm trong ai/evidence/evidence_finalization/regression.exit và ai/evidence/prearm_qualification_finalized/regression.sh. Overhead tracing toàn pipeline chưa có benchmark đối chứng; expanded tracing là cấu hình cố định được thử, không suy rộng sang cấu hình khác.

## Attempt cố định và kết quả

Evidence: ai/evidence/prearm_qualification_finalized. Manifest SHA-256 e7903685f302a494e0392f056960a7f93f819fccde5b20b57bd63e52b78bd1a5. Source, tracked diff identity, binaries, configs, scripts và validator được freeze trước run_01; freeze verified trước mỗi run thực thi. Mỗi run dùng ROS domain và Gazebo partition riêng. Không thay validator giữa hai run. Bản sửa cleanup offline sau FAIL được lưu riêng và không thuộc manifest đã chạy.

| Hạng mục | run_01 | run_02 |
|---|---:|---:|
| Harness exit | 0 | 0 |
| Acceptance | PASS | FAIL lifecycle/evidence |
| Supervisor PID | 677 | 1015 |
| Current epoch tại arm | 0 | 0 |
| Explicit arm count | 1 | 1 |
| Watchdog source age tại trace arm | 9,275 ms | 17,707 ms |
| Zero-only observation | 1,004538 s | 1,010023 s |
| Max lease age trong receive trace | 114,420 ms | 140,857 ms |
| Watchdog receive count | 147 | 120 |
| Watchdog expiration ghi được | 0 | 0 |
| Gazebo clean exit | Có | Không xác minh được; process còn sống |
| Watchdog summary dropped=0 | Có | Thiếu |
| Final nonzero commands | 0 | 0 |

Run_01 owner metadata ổn định 102,784 ms, GID 010ffb46a5029f910000000000001a03. Run_02 có 438 publish call và 438 publish return, tất cả zero. Không suy ra exact Twist matching giữa các process. Run_02 raw watchdog sequence liên tục 1–242, 120 receive; source-status/owner/arm/zero/stop assertions trước lifecycle gate đều vượt qua. Không đủ tail summary để bảo đảm log tuyệt đối đầy đủ sau đó. Không gọi run_02 là in-arm watchdog timeout.

## Timeline run_02 và lỗi được xác nhận

Cùng WSL boot ea28c212-0d30-44cc-b9fd-3ed571f00fdf, CLOCK_MONOTONIC. Epoch và simulation time được ghi riêng trong raw traces.

| Event | Monotonic seconds |
|---|---:|
| Supervisor arm transition accepted | 14135,087466036 |
| Observation start | 14135,089187671 |
| Observation end | 14136,099210922 |
| Stop trigger preflight-796 | 14136,099854957 |
| Downstream stop receipt | 14136,102565000 |
| Stop acknowledgment | 14136,103859771 |
| SIGINT gửi group 816 | 14141,392228380 |
| Wrapper wait returned code 2 | 14141,462668468 |
| Receipt còn members 869/870/871/873 | 14141,473015542 |

Launch wrapper PID 816 chạy timeout, ROS launch PID 817, Gazebo PID 869 start_ticks 1412674. Original Gazebo server_console ghi signal 2 rồi SensorsPrivate::Stop. Không có stack chứng minh vì sao Gazebo không kết thúc; không khẳng định deadlock, duplicate signal hoặc timeout propagation là nguyên nhân.

Post-failure /proc inspection xác nhận đúng Gazebo PID/start time vẫn sống, parent đã đổi sang WSL init. Đã lưu original launch/server logs, process status/thread wchan và chỉ dừng process của chính run này. SIGINT thêm 3 s và SIGTERM 3 s không đủ, cần SIGKILL; trạng thái cuối được ghi Z. Không gọi forced termination là clean exit. Raw FAIL không bị chỉnh sửa. Xem run_02_review/orphan_cleanup.json, orphan_threads.json, post_failure_processes.json và log copies.

**Lỗi harness được xác nhận:** stop(child) chờ duy nhất session leader; khi leader đã thoát sớm, helper ghi cleanup_complete dù process con còn sống. Receipt mới làm lỗi này quan sát được. Đây là lỗi phát hiện/thu dọn, chưa xác lập nguyên nhân Gazebo shutdown bị giữ hoặc code 2 của launch.

## Correction offline sau FAIL

verify_gazebo_command_path.stop giờ chờ toàn bộ active members trong process group với grace period 7 s hiện hữu, thay vì chỉ wait leader. Nếu còn member sống, gửi SIGKILL đến đúng group được probe tạo, ghi wait_timeout/signal; ghi đầy đủ members và active_members khi kết thúc. Zombie vẫn được ghi, không coi là active execution. Forced shutdown tiếp tục bị validator reject. Không thay đổi qualification đã đóng băng và không chạy lại Gazebo.

Test mới test_parent_exit_does_not_hide_a_surviving_group_member tạo process cha thoát 0 khi SIGINT và process con cố ý bỏ qua SIGINT. Test xác minh child vẫn được thấy ở timeout và bị cưỡng bức dừng; returncode 0 của cha không che khuất lỗi. Bốn offline finalization tests PASS, full regression mới 161 pytest PASS (một matplotlib warning), hai ROS packages build PASS, py_compile và diff check exit 0. Exact commands/versions/exit: ai/evidence/cleanup_group_recovery/regression.sh, regression.exit, pytest.log, colcon.log, environment.json, packages.txt và gazebo_packages_actual.txt. Gazebo được cài qua ros-jazzy-gz-sim-vendor, không có package tên gz-sim8; các lookup không khớp đã giữ nguyên, không cài lại.

## PASS / FAIL / BLOCKED / NOT RUN

- PASS: instrumentation finalization fixture, run_01 đầy đủ, zero values quan sát được ở hai run, offline process-group correction, regression 161 tests và hai builds.
- FAIL: run_02 acceptance; launch code 2, Gazebo orphan, thiếu watchdog finalization summary. Không relabel FAIL thành PASS sau sửa offline.
- BLOCKED: 10/10 qualification, Gate 1 và đề nghị mở motion. Root cause Gazebo shutdown và historical runtime latency chưa xác định.
- NOT RUN: run_03–10, integration rerun sau cleanup correction, reset/re-arm trên code hiện tại sau gate failure, moving-stop và PPO/SAC motion/training/benchmark.

Không commit vì whole integration acceptance chưa đạt. HEAD và branch giữ nguyên, working tree được bảo toàn. Exact status/diff: ai/evidence/cleanup_group_recovery/git_status.txt, git_diff_stat.txt và git_diff.txt. Không push/merge/main/Overleaf/checkpoint changes.

Bước tiếp theo trước mọi qualification mới là review failure lifecycle, kiểm tra signal/launch termination bằng offline dummy fixture hoặc stack evidence nếu được tiếp tục; không tự mở lại chuỗi 10 lượt hay chuyển sang policy motion. Sửa process-group cleanup không tự chứng minh Gazebo đã shutdown sạch hoặc historical fault được giải quyết.
