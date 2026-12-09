# Quyết định qualification trước arm

**QUALIFICATION BLOCKED, Gate 1 chưa được mở.**

| Hạng mục | Kết quả |
|---|---|
| Frozen nominal source/binary/config và một run độc lập | PASS |
| Owner GID/process/known metadata >=100 ms | PASS run_01 |
| Explicit arm, epoch 0, fresh source watchdog status | PASS run_01 |
| Quan sát zero-only 1 s và correlated stop | PASS theo raw evidence |
| Watchdog timeout 300 ms | Không expiry được ghi |
| Full cleanup/drop-counter evidence | BLOCKED, thiếu summary watchdog và clean Gazebo exit |
| Validator v1 | FAIL do test-oracle quá chặt với initial post-arm sample wait, giữ nguyên record |
| Validator v2 đánh giá lại cùng run | FAIL trace completeness |
| Qualification 10/10 | NOT ACHIEVED |
| Run_02–run_10 | NOT RUN sau blocker đầu |
| Regression mới | PASS 157 pytest, hai ROS build, py_compile/diff check |
| Historical latency 304,510 / 318,592 ms | UNRESOLVED |
| Moving-stop 0,85 s, PPO/SAC, training/benchmark | NOT RUN |

Run harness exit 0 không đủ cho acceptance khi thiếu trace lifecycle. Không thực hiện retry, không tăng ngưỡng và không đổi source watchdog để tìm PASS. Chi tiết ở prearm_10_run_qualification.md và ai/evidence/prearm_qualification.

Điều kiện tiếp theo cần review là bằng chứng shutdown/trace completion cho cấu hình hiện tại. Chưa xác lập root cause của phần log thiếu. Việc sửa validator post-arm được ghi riêng trong validator_correction.md; nó không mở gate và không đổi kết quả thiếu evidence. Không tạo commit vì qualification chưa được xác minh đầy đủ. Git status và tracked diff được lưu trong evidence cùng timestamp thực thi từng run.

## Review artifact gốc đã hoàn tất

ROS launch log gốc và Gazebo server_console của đúng run không cung cấp dropped summary hoặc exit status còn thiếu. Gazebo log dừng tại SensorsPrivate::Stop sau SIGINT. stop(child) hiện không ghi kết quả wait/escalation, vì vậy harness exit 0 chưa xác nhận Gazebo exit sạch. Review run_01_evidence_finalization_review.md ghi minimum instrumentation correction cần thiết, không áp dụng source hoặc chạy thêm mô phỏng. Run_01 tiếp tục BLOCKED, run_02–10 NOT RUN.


## Attempt mới sau evidence-finalization instrumentation

Xem evidence_finalization_verification.md và ai/evidence/prearm_qualification_finalized. Fixture finalization riêng PASS; attempt mới freeze trước chạy có run_01 PASS, run_02 FAIL acceptance/lifecycle, run_03–10 NOT RUN. Run_02 đã arm zero-only một lần, lease max 140,857 ms, 438 publish calls/returns zero, không ghi expiry; tuy nhiên launch wrapper thoát 2 và Gazebo vẫn sống, thiếu watchdog summary. Chuỗi dừng, không retry. Gate 1 BLOCKED, chưa có 10/10 PASS.

Đã lưu original launch/server logs và process identities, thu dọn riêng Gazebo orphan của run_02. Lỗi helper chỉ chờ leader được xác nhận và sửa offline để chờ cả active group; forced termination vẫn là FAIL clean-exit contract. Test process con sống sau cha exit PASS. Current regression 161 pytest PASS, hai ROS builds, py_compile/diff check PASS; ai/evidence/cleanup_group_recovery chứa lệnh và exit. Sửa này chưa chạy lại integration; không relabel run_02 và không ghép attempt cũ. Historical 304,510/318,592 ms vẫn UNRESOLVED; nguyên nhân Gazebo shutdown chưa xác định. Không commit, push/merge hay motion.


## Probe runtime không lệnh sau yêu cầu tiếp tục

Xem shutdown_runtime_verification.md và ai/evidence/shutdown_runtime_diagnosis. Hai probe không supervisor/arm/velocity publisher xác minh Gazebo/watchdog shutdown và group cleanup. Public launch events ở probe 02 đồng thời ghi robot_state_publisher exit -2 sau teardown. Harness summary PASS không đủ strict clean-exit acceptance: independent review ghi FAIL và dừng thêm Gazebo. Không có pre-arm watchdog fault hoặc nonzero commands. Gate 1 BLOCKED, qualification mới và motion NOT RUN. 161 pytest, hai ROS builds, py_compile và diff check PASS trong lượt mới. Historical latency và Gazebo hang/code2 vẫn UNRESOLVED; không sửa production code hoặc historical evidence trong lượt này.


## Bản sửa single shutdown owner được xác minh

Xem shutdown_owner_verification.md và ai/evidence/rsp_signal_diagnosis. Native actual RSP chứng minh group SIGINT tạo ba đường delivery (harness, timeout, ROS CLI), trong khi leader chỉ có một. Đã sửa harness để pidfd_send_signal đến verified CLI child, giữ GNU timeout/group fallback và mọi safety limits. 168 pytest, hai ROS builds, native single-delivery proof và independent fallback PASS. Một strict zero-only integration trên cấu hình thật PASS, lease age lớn nhất tại receive 128,815 ms; all commands zero, correlated stop, trace drop0 và all child clean exit. Lỗi cấu hình prefix ban đầu được giữ riêng, rejected trước ROS/Gazebo; không có runtime retry. Historical failures vẫn UNRESOLVED. Chưa có qualification 10/10 hoặc motion trên bản sửa ở thời điểm review này.

## Cập nhật sau attempt shutdown-owner qualification

Qualification attempt mới dừng tại `run_01` (**FAIL**): validator không tìm thấy supervisor trace summary sau khi teardown phát sinh `RCLError` do ROS context bị invalid giữa `rclpy.ok()` và final `_publish()`. Run đã arm zero-only, stop có correlated ack, watchdog không ghi expiry, nhưng supervisor exit 1 và Python trace-tail completeness UNVERIFIED. `run_02`–`run_10` **NOT RUN**. Không được tính là qualification PASS.

Đã sửa teardown và thêm 7 offline fault tests. Regression hiện tại: **175 pytest PASS**, hai ROS builds PASS, py_compile/diff-check PASS. Đây chỉ là kiểm thử offline sau sửa; chưa có ROS/Gazebo integration chạy trên source mới. Vì vậy Gate 1 tiếp tục **BLOCKED**, không bắt đầu 10-run qualification hoặc motion. Historical 304.510 ms / 318.592 ms vẫn **UNRESOLVED**.

## Kết quả post-fix integration

Supervisor cleanup patch đã qua một lần tích hợp thật: supervisor exit 0, trace `completed=true`, 1937 events, dropped=0; correlated stop ack có trước teardown. Arm zero-only, 472/472 publish đều zero; watchdog 114 receive/114 refresh, max 124.050 ms và không ghi expiration.

Strict run vẫn **FAIL** ở lifecycle: Gazebo server không dừng sau SIGINT/SIGTERM; harness kết thúc process group bằng SIGKILL sau grace hiện hành, launch returncode -9, watchdog plugin summary thiếu. `run_02`–`run_10` **NOT RUN**. Không retry hoặc nới grace/limits. Lỗi shutdown Gazebo còn unresolved; Gate 1 vẫn BLOCKED, motion không được phép.


## Qualification độc lập sau sửa parser clock — 2026-12-06

Attempt `prearm_zero_only_qualification_domain_correction_2026-12-06` đạt **10/10 PASS** với manifest `2e5474ab82cc78b64273291cf81a54b8dbb79b02cbc07c5cebcc6bb77878a8ee`. Mỗi lượt dùng domain 221–230, current epoch 0, owner GID/PID/start-time được xác minh, metadata ổn định ít nhất 100 ms, watchdog source status mới, explicit arm, cửa sổ zero-only ≥1.0 s, correlated stop, trace đầy đủ và shutdown sạch. Lease age cao nhất 146.845 ms (<300 ms); source status age cao nhất 32.165 ms; final command rows ở cả 10 lượt đều zero. Chi tiết raw: `../evidence/prearm_zero_only_qualification_domain_correction_2026-12-06/`.

Batch trước đó `prearm_zero_only_qualification_clock_parser_2026-12-06` dừng đúng run_03 **FAIL** vì runner cấp ROS_DOMAIN_ID=233; CycloneDDS từ chối domain vượt giới hạn trước khi supervisor được tạo/arm. Run_01/02 PASS và run_04–10 NOT RUN, không cộng vào attempt 10/10 mới; bằng chứng gốc được giữ ở `../evidence/prearm_zero_only_qualification_clock_parser_2026-12-06/`.

Kết luận này chỉ mở qua gate zero-only pre-arm, không chứng minh policy có thể điều khiển robot. Bài arc dừng mới trên cùng source/binary PASS: 0.011651 s theo Gazebo, 0.034245 s theo odometry, dưới 0.85 s. Nhưng SAC 0.8 s tiếp theo **FAIL**: worker sinh 11 candidate khác zero, supervisor không phát command cuối khác zero, robot không di chuyển và bắt buộc dừng chuỗi. Stage B1b overall vẫn **BLOCKED**; không chạy PPO hoặc thử lại SAC. Historical 304.510 ms / 318.592 ms vẫn UNRESOLVED.
