# Kiểm định cửa sổ lệnh trước timeout mô phỏng

Ngày 2026-12-09. Stage C đang thực hiện; C4 vẫn NO-GO. Không coi báo cáo NO-GO là hoàn tất benchmark.

## Bằng chứng nguyên nhân mới

Raw FAIL được giữ nguyên:
`ai/evidence/nav2_timeout_boundary_qualification_20261209/validation_episode120/`.
Watchdog native episode_timeout tại monotonic 83175328081649 ns; supervisor thực sự gọi publish nonzero tại 83175328698864 ns, sau 617215 ns. Hai trace cùng CLOCK_MONOTONIC/boot. Vì vậy đây là publish muộn thật, không chỉ observer nhận muộn. Downstream đã latch zero, không refresh lease sau timeout. Native fail-closed hoạt động; yêu cầu không publish nonzero sau terminal event vẫn FAIL.

Nguyên nhân của sự kiện này: supervisor phản ứng với native terminal status qua đường bất đồng bộ nên có khoảng trễ trước khi nhận trạng thái. Đây là nguyên nhân riêng, không giải thích hồi tố lỗi command-age 304.510 ms, publish 318.592 ms hoặc RuntimeError lịch sử; các lỗi đó vẫn UNRESOLVED.

## Sửa tối thiểu và phạm vi

- Không đổi native timeout 120000000000 ns, watchdog 300 ms wall hay stop acceptance 0.85 s wall.
- Lấy exact sim_ns từ native armed event đã kiểm tra boot/PID/epoch.
- Cửa sổ command đóng tại native_arm + 119 simulation seconds; giữ 1 simulation second cuối cho zero-drain, lấy từ goal stopped hold hiện hành.
- Đây là thay đổi effective active command window từ tối đa120 xuống119 s, phải công bố/freeze và dùng như nhau cho Nav2/PPO/SAC trước held-out tiếp theo. Không mô tả là120 s active window.
- Supervisor giữ zero đến khi parameter cutoff ACK và explicit confirmation thành công; candidate cũ bị loại. Confirmation không tự arm.
- Khi chạm cutoff, clock stale/rewind/epoch sai thì local latch zero, không re-arm cùng session.
- Native downstream vẫn nhận zero để giữ lease tới native120 s; không dùng Gazebo scheduled_stop để thay native timeout.
- Không dự đoán wall deadline từ real-time factor.
- Tracer giữ legacy downstream payload identity; thêm emitter_pid/emitter_boot_id độc lập để xác định tiến trình thực sự ghi timestamp.

## Kiểm chứng offline

`ai/evidence/terminal_command_drain_20261209/run_emitter_regression.sh`:
814 pytest PASS, 3 warnings; compileall và git diff --check exit0. Logs cùng thư mục.
Tests bao phủ cutoff -1/0/+1ns, ACK/confirmation interlock, stale clock/epoch, candidate cũ, arm sau latch, PID/boot/clock mismatch, native origin sai và không thay deadline120/hold1.

Verifier riêng kiểm tra accepted→confirmed→latched→native timeout; mọi nonzero publish phải nằm trong cửa sổ được xác nhận; downstream zero trước timeout; không refresh sau timeout. Clock-skew quan sát cộng max timer sim gap phải nhỏ hơn margin1 s. Đây là bound quan sát, không phải bảo đảm worst-case scheduler.

## Runtime qualification

Zero-only120sim integration: NOT RUN tại thời điểm tạo báo cáo. Không mở motion trước khi bước này PASS và kiểm tra raw traces. Stop từ đang chuyển động với guard mới: NOT RUN. Held-out mới: NOT RUN. Historical FAIL không được đổi nhãn.


## Runtime result — zero_native_timeout_01

**FAIL / motion gate BLOCKED.** Không retry qualification hoặc mở motion.
Raw: `ai/evidence/terminal_command_drain_20261209/zero_native_timeout_01/`;
analysis: `zero_native_timeout_01_analysis.json`, `zero_native_timeout_01_scan_failure_window.json`.

Parameter cutoff được chấp nhận và confirmation đã ghi trace. Run abort vì scan_stale tại sim19.345 s, chưa chạm cutoff nên không đánh giá runtime latch/native120s. Failure event ghi scan receipt age312.721ms, clock age10.046ms, odom38.552ms, TF38.021ms, downstream source38.464ms. Cả ROS/native Gazebo observation cùng thiếu scan trong khoảng này: ROS gap352.670ms, Gazebo observation gap373.260ms; scan source stamps vẫn cách34ms sim. Clock vẫn có50 messages trong cửa sổ quanh lỗi, max gap40.719ms. Chưa có timestamp thực sự Gazebo sensor publish hoặc host resource trace tại lúc lỗi, nên không khẳng định renderer/CPU/battery/middleware là root cause.

871 rows trong final_commands.csv đều zero; snapshot exception sau đó882 observed commands cũng zero. Đây là hai observation windows khác nhau. `zero_native_timeout_01_publications.json` đếm actual supervisor publish calls, không suy exact matching Twist. 0 watchdog_expired, 0 native episode_timeout (abort sớm). Không goal gửi Nav2, 0 Nav2 command. Container exit0; cleanup kết thúc.

Read-only review yêu cầu và đã bổ sung offline kiểm tra native arm trước acceptance, thứ tự ground source timestamps, và lease refresh thật liên tục giữa latch và native timeout với max gap≤300ms. Regression cuối **819 pytest PASS**, 3 warnings, reviewed_pytest.log; compileall/diff-check exit0. Two ROS packages build PASS exit0, 86s, colcon_build.log. Script build đầu tiên FAIL trước build do set-u không tương thích ROS setup; giữ ros_build_first_launcher_failure.json, script02 sửa launcher và build thành công. Không thay installed ROS.

Stop từ đang chuyển động với guard mới: **NOT RUN**. Terminal zero-drain runtime acceptance: **NOT RUN tới deadline do run FAIL scan_stale**, không coi run này chứng minh guard. Held-out mới và C4 release: **BLOCKED/NO-GO**. Historical304.510ms/318.592ms/rclpy vẫn UNRESOLVED.


## Native update classification correction và rerun

2ms zero run01 đạt native120s nhưng raw result vẫn **FAIL** ở verifier. Native status `wall=` lấy ở đầu PreUpdate; event Trace() lấy clock sau8.768microseconds trong cùng PreUpdate. Cả hai có sim_ns134922000000 đúng hard deadline. Source command_watchdog.cpp xác nhận thứ tự: now→timeout Trace→latched state→status dùng now cũ. Không có watchdog expiry hay nonzero publish. Đây là lỗi phân loại verifier theo hai thời điểm lấy mẫu khác nhau, không phải controller mất lease sớm.

Sửa verifier dùng native simulation update identity cho terminal status: chỉ chấp nhận episode_timeout khi sim_ns khớp event native/hard deadline và wheel targets zero. Status sớm1ns, sai sim update, state expired hoặc wheel nonzero đều bị từ chối; không thêm wall epsilon. Tests cuối **824 PASS**; compileall/diff-check0. Replay offline01 PASS riêng trong `zero_native_timeout_physics2ms_01_offline_replay.json`; raw FAIL giữ nguyên.

Sau correction, phiên runtime mới `zero_native_timeout_physics2ms_02/` **PASS**, exit0, phase stage_c_terminal_drain_zero_qualification. Authoritative arm14.100s, command cutoff133.100s (=arm+119), native timeout134.100s (=arm+120). Guard latch133.12…s; measured clock-skew46ms sim +max tick-gap62ms sim =108ms sim, nhỏ hơn margin1000ms. Có26 lease_refresh trong drain, max lease gap56.211ms wall. Sau latch chỉ zero; first observed downstream zero17.312ms sau latch. Native timeout vẫn độc lập, không bị scheduled_stop thay thế. Các chỉ số stop ở zero run không phải moving-stop evidence; pre_latch_odometry_motion_observed=false.

2ms là validation performance candidate, chưa freeze toàn benchmark. Không có moving-stop trên dynamics2ms hoặc navigation với guard mới; các mục đó **NOT RUN**. C4 giữ NO-GO. Chỉ cân nhắc mở bounded requalification sau khi review raw PASS này; không coi lịch sử304.510ms/318.592ms/rclpy được giải quyết.
