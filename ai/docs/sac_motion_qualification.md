# B75–B80: đánh giá điều kiện chạy SAC có chuyển động

## Trạng thái cuối cùng — B1b chưa hoàn tất

SAC controlled run đã **FAIL** sau khi zero-only 10/10 và bài arc-stop PASS: worker tạo 11 candidate khác zero, nhưng 454 mẫu /cmd_vel đều zero; odometry/Gazebo không ghi nhận chuyển động. Không đạt goal. Supervisor và worker đều kết thúc với RuntimeError tại
clpy.executors._take_subscription; traceback chưa xác định subscription nào. Dừng mọi policy motion sau failure; PPO, retry SAC, navigation dài và benchmark **NOT RUN**. B1b **BLOCKED**.

Checkpoint SHA-256 trực tiếp xác minh là 9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54, khớp run config, execution manifest và checkpoint manifest. Một giá trị 40 ký tự sai trong bản tóm tắt đã được sửa; xem ../evidence/b1b_motion_gate_2026-12-06/checkpoint_digest_reconciliation.json. Raw SAC trace không bị sửa.

Stage C chưa có checklist/task IDs/acceptance criteria chính thức trong source hiện có, các handoff đã kiểm tra hoặc tài liệu remote được fetch. Stage C **BLOCKED vì thiếu scope; NOT RUN**, không được suy diễn từ kế hoạch Nav2 hoặc Week 11.

## Đánh giá trước batch zero-only và SAC run (lịch sử; đã được kết quả mới bên dưới supersede)

## Quyết định của lần preflight cũ

**Dừng tại Gate 1. SAC motion NOT RUN.** Một preflight zero-only mới với harness đã bổ sung trace clock thất bại trước khi arm: supervisor thoát do `RuntimeError` trong `rclpy.executors._take_subscription`; phép kiểm tra publisher duy nhất của `/cmd_vel` không đạt. Vì đây là cổng bắt buộc, không chạy lại preflight, không khởi động worker SAC và không phát candidate nonzero của SAC.

Checkpoint lịch sử `/mnt/c/Users/Viet.Nguyen.Van/projects/robot-aplus-week9-rl/results/sac/extended_seed0/final_model.zip` có 3.116.698 byte, SHA-256 `9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54`, khớp manifest trước. Chỉ đọc/hash; không load vào worker trong lượt này. Xem `../evidence/sac_motion_qualification/checkpoint_manifest.json`.

## Trình tự của lần preflight cũ trước khi SAC được cho phép

1. Kiểm tra nhánh `feat/gazebo-policy-adapter` tại `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`, working tree sạch lúc bắt đầu, AGENTS.md, supervisor, worker, Gazebo watchdog/launch, B69–B74 và giới hạn dừng. Watchdog 300 ms; `STOP_TIME=0.85` s không đổi.
2. `policy_preflight` zero-only PASS: ROS `/clock` và Gazebo `/world/aplus/clock` mỗi bên một publisher, 360 tia scan, một owner `/cmd_vel`, đường Gazebo một publisher; correlated stop service được watchdog nhận.
3. `stop_preflight` zero-only PASS: scan front 1,100067 m so với hình học 1,100042 m, sai số tối đa 0,005791 m; emergency-stop service độc lập hoạt động.
4. `arc_stop` PASS với candidate 0,02 m/s + 0,04 rad/s trong fixture cô lập. Đây là bài dừng ngắn bắt buộc dùng mã hiện tại trước SAC. Đường final vẫn do supervisor sở hữu, arm log xác nhận epoch 0, `clock_publishers=1`, `clock_pending=False`, có inputs/TF và downstream `zero_only`.
5. Trước SAC, harness được chỉnh để tính cửa sổ điều khiển từ lúc supervisor arm, dự kiến trigger stop tại 0,60 s và abort process độc lập tại 0,70 s; thêm raw ROS/Gazebo clock, kiểm epoch, fingerprint supervisor/inputs/launch. **Logic mới chưa được thử bằng chuyển động SAC.**
6. `policy_preflight_updated` zero-only FAIL. `verify_policy_navigation.py:293` không thấy đúng một owner `/cmd_vel`; supervisor log kết thúc bằng `RuntimeError: Unable to convert call argument '0' to Python object` tại `rclpy.executors._take_subscription`. Watchdog log: `awaiting_command → zero_only → expired` với `wheel_targets_zero=true` xuyên suốt. Gazebo log ghi `command_age_ms=300.678`, `paused=0`. Không có `arm_transition`, không có worker log; 65 pose mẫu đều x=y=yaw=0. Không ghi được danh sách endpoint tại thời điểm assert, nên chưa phân biệt được owner rỗng và graph bất thường khác; crash supervisor là quan sát trực tiếp.

Mỗi phiên dùng ROS_DOMAIN_ID/GZ_PARTITION riêng: 211/212/213/214, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, OGRE2 headless, `QT_QPA_PLATFORM=offscreen`, `LIBGL_ALWAYS_SOFTWARE=1`. Các lệnh thực tế được ghi trong log và ví dụ:

```bash
timeout -k 12s 110s python ai/scripts/verify_policy_navigation.py --phase preflight --output PATH
timeout -k 12s 60s python ai/scripts/qualify_gazebo_stop.py --phase preflight --output PATH
timeout -k 12s 65s python ai/scripts/qualify_gazebo_stop.py --phase arc_emergency_stop --preflight PATH/approved_fixture.json --output PATH
```

Dùng Python từ `/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/bin/python`, source ROS Jazzy và install của hai package; PYTHONPATH gồm `ai/src:ai/scripts`. Lệnh SAC `--algorithm sac --phase bounded_navigation` **không chạy**. Không có kết quả hành động SAC, quỹ đạo SAC, khoảng cách goal SAC hay tỷ lệ thành công SAC để báo cáo.


## SAC controlled motion verification sau zero-only 10/10 — 2026-12-06

**FAIL — dừng tại SAC đầu tiên; PPO và mọi lần thử tiếp NOT RUN.** Prearm 10/10 và một moving-stop arc ngắn mới PASS, nên một SAC policy test duy nhất được chạy trong fixture cô lập. Checkpoint không sửa, hash `9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54` khớp manifest. Window đặt 0.60 s (hard cap <0.80 s), external abort process 0.70 s, limits 0.02 m/s và 0.04 rad/s, watchdog 300 ms, stop criterion 0.85 s.

Worker phát 11 candidate khác zero (linear 0.01116–0.02 m/s, angular 0.04 rad/s), nhưng final `/cmd_vel` có 0 nonzero trên 454 rows. Supervisor log ghi `stale_feedback`, `missing_command`, `stale_command`; không đủ bằng chứng để gán toàn bộ việc reject cho một nguyên nhân duy nhất. Odometry max |v| `5.16e-14 m/s`, Gazebo pose displacement 0 m, zero nonzero wheel-target rows. Goal distance ban đầu 0.8 m, goal **không đạt**. Run harness dừng vì `first_motion is not None` không đạt; stop latency từ chuyển động không đo được.

Stop event `sac-bounded_navigation-6213`: trigger monotonic 29856.331019448 s; downstream receipt 29856.333377 s; supervisor detected 29856.337347028 s; zero published 29856.341170302 s. Watchdog giữ `wheel_targets_zero=true`; stop event path được xử lý nhưng đây không phải moving-stop proof cho SAC do robot chưa từng đi. Policy window tới trigger là 0.60584 s, trong cap.

Cả supervisor và worker đều thoát với `RuntimeError: Unable to convert call argument '0' to Python object` ở `rclpy.executors._take_subscription`. Traceback không nêu subscription/topic cụ thể; root cause vẫn **UNRESOLVED**. Worker stderr cũng cho thấy OpenCV extension build với NumPy 1.x đang import vào NumPy 2.5.4 và báo ABI warning/error, dù worker tiếp tục khởi tạo, arm state và phát candidate. Tác động của ABI warning tới cadence/inference chưa được chứng minh. Không patch ROS, không catch/ignore error, không đổi env dependencies trong lượt này.

Raw evidence: `../evidence/b1b_motion_gate_2026-12-06/sac_08s_run1/` (commands, checkpoint hash, `worker.log`, `supervisor.log`, `watchdog.log`, candidates/final commands, odometry/Gazebo pose, clock, endpoints, lifecycle, external abort). Preliminary manual hash mismatch was rejected before ROS launch and preserved separately at `../evidence/b1b_motion_gate_2026-12-06/sac_08s/precheck_failure.txt`; it caused no motion and is not this SAC run.


## Offline consistency review after the SAC run — no simulator restarted

Đối chiếu raw CSV, stop trigger, supervisor/worker logs và source timestamp semantics:

- candidates.csv: 23 messages quan sát được, trong đó 11 có velocity khác zero. Một candidate khác zero được recorder nhận trước thời điểm arm; supervisor arm path xóa candidate cũ trước khi cho phép policy command. Ba candidate khác zero được nhận trong cửa sổ arm đến stop (0,6058395 s); bảy candidate khác zero đến recorder sau stop. Đây là timestamp window analysis, không phải exact ID correlation. Worker tiếp tục có candidate sau stop, nhưng supervisor final output vẫn zero do safety stop/latch.
- Tất cả 23 giá trị
eceipt_wall - created_wall nằm trong 6,182–96,564 ms. created_wall là monotonic timestamp ghi ở worker trước inference;
eceipt_wall là monotonic timestamp trong recorder. Khoảng này gồm thời gian inference và ROS delivery; không thể tách chúng thành transport latency.
- ccepted_commands.csv: 454 bản ghi, không có nonzero /cmd_vel. odometry.csv và gazebo_pose.csv không cho thấy chuyển động; goal không đạt.
- Supervisor chỉ log thay đổi reason stale_feedback, missing_command, stale_command, rồi downstream_stop; log này không có một decision record cho từng candidate và không chứng minh candidate nào bị từ chối vì reason nào. Do đó nguyên nhân không có lệnh cuối vẫn **UNRESOLVED**.
- Cả hai traceback dừng trong generic
clpy.executors._take_subscription; message không nêu topic/subscription. NumPy/OpenCV ABI warning có trong worker startup, nhưng chưa có bằng chứng nó gây lỗi executor hoặc làm action bị loại.

### Checklist audit P0–P5 từ review độc lập

- **P0 CSV integrity — PASS:** 8 CSV (candidate, final command, observation, odometry, Gazebo pose, scan health, ROS clock, Gazebo clock) có tổng 33.266 rows; không có dòng thiếu/truncated, cell số NaN/Inf hoặc timestamp reception trùng/đảo thứ tự ở các file có wall timestamp. Các CSV không có sequence column được ghi rõ là không thể sequence-match.
- **P1 candidate→final reconciliation — BLOCKED:** count/window analysis có trong offline_sac_evidence_audit.json; không có unique ID giữa TwistStamped candidate và Twist final nên không tạo bảng giả per-message.
- **P2 supervisor rejection — PARTIAL:** log ghi transitions stale_feedback, missing_command, stale_command, downstream_stop; chúng không phải record cho từng candidate. Exact reject reason từng lệnh không xác định.
- **P3 exception timeline — BLOCKED:** raw traceback cho biết _take_subscription, nhưng không có topic/subscription attribution hoặc monotonic timestamp của chính exception. Process lifecycle và log ordering được giữ trong raw evidence; chúng không đủ để định vị exception chính xác tương quan từng candidate.
- **P4 command path — PARTIAL:** candidate recorder và final ROS /cmd_vel recorder hoạt động; final chỉ zero. Với riêng run SAC này không có trace per-message của bridge receive/forward và Gazebo watchdog lease refresh có thể match với một candidate.
- **P5 pure-function replay — NOT RUN:** không có exact supervisor callback-time SafetyFeedback (sensor/TF/goal stamps) và command decision record. Replay bằng nearest observation sẽ tự tạo giả định về thời điểm/candidate và không phải replay hợp lệ của run. Không chạy ROS, Gazebo hoặc policy trong audit này.

Kết luận offline: các raw record nhất quán với **candidate generation nhưng fail-closed final-command rejection/no motion**. Không có bằng chứng goal-directed motion. Không có per-message ID để liên kết riêng từng candidate với supervisor decision. Cần offline diagnosis với fixture/mocks có topic-callback attribution trước khi xem xét lại motion gate; không chạy lại SAC/PPO trong lượt này.


## Addendum — bounded SAC motion requalification (2026-12-08)

The previous no-motion SAC run remains **FAIL**. A new isolated run with the persistent native Gazebo arm client demonstrated bounded SAC-driven motion and stopping: two nonzero current-window candidates produced three supervisor-owned final commands, with 0.733 mm Gazebo displacement and +0.003315 rad yaw. Stop was confirmed in 8.823 ms by Gazebo pose and 145.215 ms by odometry, under the unchanged 0.85 s limit. Goal distance increased slightly and the goal was not reached. The old 62-character checkpoint digest was rejected before simulation; direct file hashing yielded the 64-character digest recorded in the new evidence without changing the historical manifest. See [detailed addendum](b1b_bounded_policy_motion_qualification_2026-12-08.md) and raw artifacts under `../evidence/estop_probe_diagnosis_20261208_01/`. Historical watchdog/publish/rclpy causes remain unresolved; longer navigation and Stage C motion remain not run/not authorized.
