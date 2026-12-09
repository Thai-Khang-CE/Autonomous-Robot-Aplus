# Chẩn đoán shutdown contract offline trong Stage B1b

## Phạm vi và quyết định

Tiếp tục review failure của attempt e7903685f302a494e0392f056960a7f93f819fccde5b20b57bd63e52b78bd1a5. Không tạo project stage mới. Không chạy Gazebo, supervisor, robot, qualification hay policy trong các fixture này; chỉ ROS launch với dummy Python processes. **Gate 1 vẫn BLOCKED.** User đã cho phép motion Gazebo sau từng gate PASS, nhưng gate này chưa đạt.

Đã gửi kết quả run_02 vào cuộc trò chuyện ChatGPT đang mở ở Chrome theo quyền user cấp và đọc phản hồi review. Review đồng ý phân loại lifecycle/evidence FAIL và kiểm tra offline trước mọi qualification mới. Đây là tham khảo kỹ thuật, không thay thế bằng chứng hoặc quyết định authorization của user.

## Evidence được bảo toàn

ai/evidence/prearm_qualification_finalized giữ nguyên frozen manifest, validator, run_01 PASS, run_02 FAIL và run_03–10 NOT RUN. Bản sao log gốc cùng /proc status/thread wchan ở run_02_review. Forced cleanup riêng PID 869/start_ticks 1412674 được ghi, không dùng pkill hoặc kill processes ngoài fixture. Snapshot sau cùng ai/evidence/cleanup_group_recovery/final_process_audit.json không thấy process đang chạy có qualification partition.

ai/evidence/shutdown_contract có dummy_child.py, dummy.launch.py, run.py, event JSONL, trước-shutdown PID/PGID, launch logs, lifecycle receipts và copied ROS Python source dùng để kiểm tra. preservation_hashes.json giữ checksum raw; không sửa lại runner hoặc raw sau FAIL.

## Chuỗi thực thi và mốc instrument

Fixture dùng đúng wrapper timeout -k 6s -s INT 90s ros2 launch <dummy.launch.py>, Popen(start_new_session=True), SIGINT đến process group. Dummy child cài SIGINT/SIGTERM handlers và append và fsync mỗi event. Mỗi event có CLOCK_MONOTONIC ns, boot ID, PID, PPID, PGID; không có message hoặc command ROS.

Cases graceful/delayed/missing_summary dùng fixed helper chờ group. Case legacy_graceful tái hiện pattern cũ wait leader trước, sau đó helper mới thu dọn fixture; signal thêm do cleanup này được ghi riêng. Không dùng case legacy để suy luận số tín hiệu của real run_02.

## Kết quả thực chạy

| Case | Wrapper exit | Dummy signal nhận | Summary | Kết quả fixture |
|---|---:|---|---|---|
| legacy_graceful | 0 | SIGINT x3 | Có | PASS |
| group_graceful | 0 | SIGINT x2 | Có | PASS |
| group_delayed | 0 | SIGINT x2 | Có sau delay 1 s | PASS |
| group_missing_summary | 0 | SIGINT x2 | Cố ý không ghi | PASS cho phép thử missing-summary; không đủ qualification |
| group_ignores_signals | -9 | SIGINT x2, SIGTERM | Không | Runner FAIL do assertion về nguồn escalation |

Case thứ năm không còn active member ở receipt cuối. ROS launch ghi escalation SIGTERM sau 5 s. Wrapper wait trả -9 và toàn group biến mất sau 6,030336188 s từ SIGINT. Điều này phù hợp timeout -k 6s; không có kernel signal-sender trace để khẳng định ai gửi SIGKILL. Helper chưa chạm deadline 7 s, nên chính nó không ghi SIGKILL. Assertion của runner đòi helper phải tự gửi SIGKILL là quá cụ thể. Giữ exit.txt=1 và runner.log nguyên trạng; ignored_signal_review.json là phân tích riêng trên raw, không biến runner FAIL thành PASS và không chạy lại case.

Các fixture cho thấy group SIGINT có thể đi qua nhiều đường forwarding và clean wrapper exit 0 không bảo đảm summary có mặt. Không suy ra signal multiplicity là nguyên nhân real run_02. Fixture chưa tái hiện wrapper exit 2.

## Giải thích exit-code có thể chứng minh

GNU timeout help ghi: 124 là timeout deadline, 125/126/127 là lỗi wrapper/command; các trường hợp còn lại trả exit status của command, hoặc 137 khi kill. Khi chính wrapper bị SIGKILL, subprocess.returncode có thể là -9. Không gán code 2 của run_02 thành timeout, Gazebo crash hoặc kill từ dữ liệu hiện có.

ROS source local được copy: ros2cli_source.py có except KeyboardInterrupt: rc = signal.SIGINT (giá trị 2). launch_service_source.py bắt KeyboardInterrupt trong run loop, còn CancelledError và exception tạo return_code=1. Vì vậy code 2 có một đường phát sinh hợp lệ ở ROS CLI do KeyboardInterrupt ngoài chỗ launch xử lý; điều đó chưa chứng minh đây là đường thực tế của run_02. Không có trace native/signal tại thời điểm lịch sử để xác lập.

Gazebo log thật dừng tại SensorsPrivate::Stop sau signal 2. /proc inspection sau đó xác nhận process còn sống trước forced cleanup, không chỉ là snapshot zombie ngay sau parent wait. Thread wchan không cung cấp native call stacks đủ để gọi đây là deadlock. Root cause vì sao Gazebo không shutdown và vì sao launch thoát 2 vẫn UNRESOLVED.

Watchdog summary được ghi trong destructor sau StopTrace join. Process không đến finalization hoặc bị SIGKILL có thể không sinh summary; thiếu summary không tự chỉ ra writer join bị kẹt. Không sửa watchdog logic hoặc bỏ yêu cầu summary để tìm PASS.

## Correction đã được kiểm chứng offline

Helper trước đây chỉ child.wait(7), có thể xong khi timeout/launch leader exit nhưng Gazebo vẫn sống. Helper mới chờ active members của đúng process group trong cùng grace 7 s, ghi timeout và escalation nếu cần; chỉ zombie được ghi riêng khỏi active execution. Test thực fork process con bỏ qua SIGINT, cha exit 0 đã xác minh helper tiếp tục chờ và kill group thay vì coi leader exit là cleanup thành công. Forced signal hoặc orphan/zombie evidence vẫn không đạt contract clean-exit của qualification đã freeze.

Không thay đổi 300 ms watchdog, 0,85 s stop criterion, owner identity, QoS hoặc arm logic. Không áp dụng speculative signal-target redesign. Không có integration rerun sau correction.

## Verification và giới hạn

- PASS: 4/4 offline evidence-finalization tests, full current 161 pytest, hai ROS builds, py_compile và diff check. Commands/exit trong ai/evidence/cleanup_group_recovery.
- PASS: bốn dummy case hoàn tất theo expectation; raw review của abrupt-kill case phân biệt được helper timeout với wrapper exit.
- FAIL: original dummy runner assertion ở case thứ năm được giữ; frozen qualification run_02 vẫn FAIL lifecycle/evidence.
- BLOCKED: root cause real shutdown, Gate 1, yêu cầu qualification 10/10. Historical watchdog 304,510 ms và publish 318,592 ms vẫn UNRESOLVED.
- NOT RUN: thêm real preflight/qualification, current reset/re-arm, moving-stop và PPO/SAC motion, training/benchmark.

Không commit vì whole integration acceptance chưa đạt. HEAD 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158, branch feat/gazebo-policy-adapter. Exact current Git status/diff ở ai/evidence/cleanup_group_recovery/git_status.txt, git_diff_stat.txt và git_diff.txt; toàn bộ uncommitted work còn nguyên. Dừng focused review, không mở qualification mới bằng cách nối run_03 hoặc sửa tiêu chí attempt cũ.


## Review kết thúc qua Chrome

Đã gửi kết quả offline cuối cùng và đọc phản hồi ChatGPT: review đồng ý khép focused review, giữ run_01 PASS / run_02 FAIL / run_03–10 NOT RUN và Gate 1 BLOCKED. Bản sửa cleanup chỉ PASS ở mức offline, chưa chứng minh shutdown Gazebo đã sửa. Không có yêu cầu tạo stage mới hoặc nghiên cứu vòng tiếp theo. Quyền motion có điều kiện của user chỉ áp dụng sau các mandatory gate PASS. Phản hồi tham khảo không được dùng để thay đổi nhãn raw evidence hoặc mở gate.


## Probe runtime không lệnh sau yêu cầu tiếp tục

Xem shutdown_runtime_verification.md và ai/evidence/shutdown_runtime_diagnosis. Hai probe không supervisor/arm/velocity publisher xác minh Gazebo/watchdog shutdown và group cleanup. Public launch events ở probe 02 đồng thời ghi robot_state_publisher exit -2 sau teardown. Harness summary PASS không đủ strict clean-exit acceptance: independent review ghi FAIL và dừng thêm Gazebo. Không có pre-arm watchdog fault hoặc nonzero commands. Gate 1 BLOCKED, qualification mới và motion NOT RUN. 161 pytest, hai ROS builds, py_compile và diff check PASS trong lượt mới. Historical latency và Gazebo hang/code2 vẫn UNRESOLVED; không sửa production code hoặc historical evidence trong lượt này.
