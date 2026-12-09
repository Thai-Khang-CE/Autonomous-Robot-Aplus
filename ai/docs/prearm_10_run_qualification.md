# Qualification zero-only trước arm

## Kết quả thực hiện

Chuỗi đã dừng tại run_01 do evidence cleanup không đầy đủ. Harness báo PASS và exit 0, nhưng acceptance độc lập BLOCKED. Lượt 2–10 NOT RUN. Không có 10/10 qualification PASS.

User cho phép tiếp tục công việc sau trao đổi Chrome. Qualification dùng cấu hình nominal hiện tại, ROS 2 Jazzy, Gazebo Harmonic 8.15.0, bridge diagnostic overlay đã kiểm chứng, cùng các limit có sẵn. Không chạy PPO/SAC, training hoặc moving-stop.

## Cấu hình cố định trước chạy

Mỗi run có domain riêng 111–120, partition robot_aplus_qualification_prearm_run_NN, output directory riêng. Manifest ban đầu SHA-256 eeff455fec5f3f9c1057c2d345721e4566bf3fbd9af4c6fb181ab0ad6904f93b lưu HEAD, tracked diff hash, source/test/config hashes, installed watchdog/bridge binary hashes. File qualification.json ghi tiêu chí trước run_01. Các file ở ai/evidence/prearm_qualification.

Owner phải đúng native GID, PID/boot/start time, metadata known ổn định 100 ms, discovery deadline 3 s không reset theo metadata. Recheck trước arm và suốt cửa sổ quan sát. Watchdog status source-age tối đa 300 ms, clock đơn/current epoch, sensors/TF phải hợp lệ ở arm. Chỉ một explicit arm, không phát candidate. Cửa sổ zero-only sau arm 1,0 s. Correlated stop và trace/lifecycle evidence phải đủ. External timeout 85 s. Dừng chuỗi ở lỗi chạy hoặc validation đầu tiên.

Script verify_policy_navigation.py thêm tùy chọn --zero-arm-observation-seconds, chỉ dùng với --verify-zero-arm ở phase preflight. Không đổi supervisor/bridge/watchdog semantics trong qualification. Giá trị có giới hạn [0,2] s và được cố định 1,0 s cho chuỗi. Source đầy đủ được lưu before.patch và reviewed.patch.

## Dữ liệu run_01

| Quan sát | Kết quả |
|---|---:|
| Harness process exit | 0, PASS |
| Owner metadata known ổn định | 271,312 ms |
| Watchdog source age tại arm trace | 11,696 ms |
| Explicit arm | accepted một lần, epoch 0 |
| Cửa sổ quan sát | 1,000216 s |
| Lease age lớn nhất | 140,924 ms |
| Watchdog expiration | 0 event trong raw trace |
| Supervisor publish calls | 472, tất cả zero |
| Observer final command rows | 69, tất cả zero |
| Watchdog receive / refresh | 124 / 124, local sequence liên tục |
| wheel_targets_zero=false | 0 |
| Correlated stop | preflight-442 |
| Cleanup trace summary dropped=0 | Thiếu |
| Xác nhận Gazebo exit sạch trong launch.log | Thiếu |
| Acceptance | BLOCKED |

Stop trigger 12426,763509390 s, downstream receipt 12426,764843 s, ack 12426,765911307 s. Watchdog tiếp tục báo emergency_stop, wheel targets zero tới 12432,518052 s. Không dùng zero command publication để suy ra moving-stop acceptance.

## Lỗi validator do phép thử đặt thêm

Validator v1 yêu cầu mọi timer sau arm phải có missing_command ngay lập tức. Source CommandSafetySupervisor._feedback_fault đã yêu cầu scan và odom nhận sau armed_at. Các timer đầu vì vậy có thể giữ zero với stale_feedback trong khi chờ samples mới. Raw run_01 có stale_feedback ở 1,705 / 44,877 / 95,611 ms rồi missing_command ở 147,621 ms. Điều kiện v1 do qualification mới đặt thêm đã không phản ánh source contract này.

Đã bảo toàn validator_v1.py, outcomes_validator_v1.json, runs_validator_v1.csv, frozen_manifest_validator_v1.json và validation_error.log. Validator v2 trên cùng raw data cho phép giai đoạn chờ sample ban đầu trong max_sample_age hiện hữu 300 ms, sau đó yêu cầu trạng thái healthy liên tục. Không chạy lại integration run_01. Không đổi production source, timeout, world, run parameters hay thresholds.

Validation v2 vẫn FAIL tại thiếu watchdog_trace_summary dropped=0. Source chỉ phát summary đó khi plugin teardown gọi StopTrace. launch.log hiện cũng không ghi Gazebo finished cleanly. Vì vậy chưa đủ chứng minh lifecycle hoàn tất sạch hay không mất trace ở tail. /proc review sau abort không còn các process qualification, nhưng không xác lập được exit code Gazebo. Không suy đoán destructor hang hoặc cause của cleanup từ việc thiếu log.

Bản v2 được lưu riêng, review_manifest_validator_v2.json ghi duy nhất validator thay đổi so với initial manifest. freeze_review.txt xác nhận mọi production source/binary/config giữ cùng hash. Bản FAIL v1 không bị đổi thành PASS. Run_01 acceptance cuối vẫn BLOCKED do thiếu evidence bắt buộc, run_02–10 không thực thi.

## Hồi quy hiện tại và giới hạn

157 pytest PASS, một matplotlib warning, hai ROS package build PASS. py_compile và git diff --check exit 0. regression_final.exit, pytest_final.log và colcon_final.log là kết quả mới. Lệnh exact nằm trong regression_after_review.sh; run_one.sh và batch.py giữ lệnh qualification. runs.csv có từng run và NOT RUN cho các lượt còn lại.

Chi phí tracing toàn pipeline chưa có benchmark đối chứng. Mức tracing cố định expanded, sampler resources 100 ms, bridge mmap CPU/wall và watchdog async. Không coi healthy armed window là giải thích historical latency. Historical expiration 304,510 ms và publish 318,592 ms vẫn UNRESOLVED.

Working tree chưa commit. Branch feat/gazebo-policy-adapter, HEAD 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158. Exact Git status/diff trong evidence. Không push/merge/main/Overleaf/checkpoint edits.


## Attempt mới sau evidence-finalization instrumentation

Xem evidence_finalization_verification.md và ai/evidence/prearm_qualification_finalized. Fixture finalization riêng PASS; attempt mới freeze trước chạy có run_01 PASS, run_02 FAIL acceptance/lifecycle, run_03–10 NOT RUN. Run_02 đã arm zero-only một lần, lease max 140,857 ms, 438 publish calls/returns zero, không ghi expiry; tuy nhiên launch wrapper thoát 2 và Gazebo vẫn sống, thiếu watchdog summary. Chuỗi dừng, không retry. Gate 1 BLOCKED, chưa có 10/10 PASS.

Đã lưu original launch/server logs và process identities, thu dọn riêng Gazebo orphan của run_02. Lỗi helper chỉ chờ leader được xác nhận và sửa offline để chờ cả active group; forced termination vẫn là FAIL clean-exit contract. Test process con sống sau cha exit PASS. Current regression 161 pytest PASS, hai ROS builds, py_compile/diff check PASS; ai/evidence/cleanup_group_recovery chứa lệnh và exit. Sửa này chưa chạy lại integration; không relabel run_02 và không ghép attempt cũ. Historical 304,510/318,592 ms vẫn UNRESOLVED; nguyên nhân Gazebo shutdown chưa xác định. Không commit, push/merge hay motion.

## Qualification attempt tiếp theo: shutdown race trong supervisor

Một qualification attempt riêng, freeze manifest `f39d2d9368e1b80d65c73e9e7025d130abf293b6eac33b899997e1df37f0ab6f`, dừng ngay ở `run_01` khi validator không tìm thấy `supervisor.jsonl.summary.json`. Harness exit 0 không thay thế validator: run là **FAIL**, không PASS. `run_02`–`run_10` là **NOT RUN**; không retry và không ghép các lượt khác.

Run đã explicit-arm ở epoch 0 với source status age 10.885 ms, ghi nhận 474 cặp publish-call/return và tất cả giá trị zero, max downstream lease/receive age 109.191 ms, không có watchdog-expiration event trong trace, correlated stop `preflight-459` được downstream nhận và ack. Watchdog summary có 230 events, dropped=0, writer joined. Tuy nhiên Python supervisor thoát 1 và writer summary vắng mặt nên tail của Python trace không được xác minh. Những số liệu này không biến run thành PASS.

Traceback tại `ai/evidence/prearm_shutdown_owner_qualification/run_01/supervisor.log` xác nhận SIGINT tạo `KeyboardInterrupt` trong `rclpy.spin`; trong `finally`, `rclpy.ok()` còn cho phép đi vào final `_publish(Velocity())`, nhưng `count_publishers()` gặp `RCLError: rcl node's context is invalid`. Việc đóng input, destroy node và trace writer bị bỏ qua. Đây là lỗi shutdown/evidence completion của run mới; không phải bằng chứng watchdog timeout trong armed window, và không giải thích historical expiration 304.510 ms hay publish interval 318.592 ms.

Đã áp dụng sửa nhỏ trong `ros_command_supervisor.main`: bắt riêng `KeyboardInterrupt`; disarm/xóa candidate và không gọi thêm ROS graph/publish operation trong teardown bị interrupt; nested `finally` vẫn thử đóng input, destroy node, ghi/đóng trace rồi `try_shutdown`. Lệnh stop có tương quan đã ack trước teardown; watchdog độc lập còn nguyên. Unexpected executor/runtime errors không bị nuốt. 7 test fault-injection offline mới cùng full suite **175 PASS**, hai ROS package builds PASS, `py_compile` và `git diff --check` PASS theo `run_01_review/current_regression`. Sửa này chưa được chạy trong ROS/Gazebo.

Vì attempt đã FAIL, không chạy lại integration hoặc các run còn lại trong chuỗi này. Cần review riêng rồi mới được mở attempt qualification mới. Qualification zero-only 10/10 vẫn **BLOCKED**; PPO/SAC motion vẫn **NOT RUN / NOT AUTHORIZED**.

## Post-fix qualification attempt mới và kết quả dừng

Sau bản sửa supervisor cleanup, attempt corrected-prefix độc lập dùng manifest mới `8cd1c595220a646d93d438a1efbfdcf30e6a79f22a5b1fc9eb6726a406a84ae1` tại `ai/evidence/postfix_shutdown_qualification_guarded`. Một invocation trước đó với prefix partition sai được guard từ chối trước khi khởi tạo ROS/Gazebo và giữ riêng ở `ai/evidence/postfix_shutdown_qualification`; không tính là runtime test.

Corrected-prefix run_01 thực hiện strict zero-only preflight; source status/epoch, unique owner, arm và cửa sổ zero-only qua các điều kiện validator trước lifecycle gate. Supervisor sau fix thoát 0 với trace summary đầy đủ: 1937 events, dropped=0. Có 472 publish call/return đều zero. Watchdog trace có 114 receive/114 lease refresh; max age 124.050 ms, không có expiration event được ghi. Stop `preflight-644` có downstream receipt và ack.

Run vẫn **FAIL** vì Gazebo server không dừng sạch: launch gửi SIGINT đến owner đã xác minh, các ROS child thoát 0 nhưng gz-1 không dừng trong 5 s nên nhận SIGTERM; sau grace 7 s harness phát SIGKILL, launch wrapper returncode -9. Plugin summary không xuất hiện và strict validator từ chối lifecycle. Run_02–run_10 **NOT RUN**, dừng theo first-failure rule.

Kết quả xác nhận tích hợp rằng supervisor cleanup fix đã xử lý shutdown của chính supervisor, nhưng chưa khôi phục acceptance toàn hệ thống. Nguyên nhân Gazebo server shutdown hang vẫn chưa biết; không thay timing/criteria hoặc sửa speculative. Gate 1 tiếp tục BLOCKED.


## Attempt độc lập sau sửa parser và giới hạn domain — 2026-12-06

Manifest frozen `2e5474ab82cc78b64273291cf81a54b8dbb79b02cbc07c5cebcc6bb77878a8ee`; cùng source/binary/validator, domain IDs 221–230, stop-on-first-failure. Kết quả **10/10 PASS**; mọi lượt explicit arm/stop, 1.000–1.0045 s zero-only window, all final Twist rows zero, trace summary/drop counters và launch cleanup PASS. Max watchdog lease age **146.845 ms**, max source status age **32.165 ms**, min owner metadata stability **100.730 ms**. Tất cả 10 lượt cùng WSL boot ID `ea28c212-0d30-44cc-b9fd-3ed571f00fdf`; no stale process remained after run. Raw per-run logs, CSV, lifecycle journals, outcomes và scripts: `../evidence/prearm_zero_only_qualification_domain_correction_2026-12-06/`.

Attempt ngay trước đó có run_03 FAIL trước ROS initialization vì ROS_DOMAIN_ID=233; lỗi này được giữ nguyên và không tính vào attempt 10 lượt trên. Attempt corrected chỉ thay domain allocation sang miền hỗ trợ, không đổi watchdog/stop limits hoặc acceptance. SAC policy gate sau 10/10 vẫn FAIL, nên 10/10 chỉ chứng nhận zero-only pre-arm reliability.
