# B1b — readiness cuối và độ trễ handoff arm

## Phạm vi và bằng chứng

Tiếp tục cùng Stage B1b trên branch `feat/gazebo-policy-adapter`, HEAD `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`. Dùng lại ROS Jazzy, Gazebo Harmonic 8.15.0, Python 3.12.3, venv và overlay `arm_probe_verification_20261208`; không cài package hoặc thay checkpoint. World validation `open-validation-00-00`, LiDAR 20 Hz simulation, caps 0,02 m/s và 0,04 rad/s. Mỗi run là một process/domain/partition riêng.

Evidence: `ai/evidence/b1b_navigation_gate_current_20261208/`. Cùng boot ID `52dd9e54-ea03-480f-b64d-38c797ce6fe3`, `CLOCK_MONOTONIC`; simulation time lưu riêng. Python trace không có trường clock: auditor đối chiếu source `time.monotonic_ns`, interpreter, provenance hash và boot ID thay vì gán trường giả. Không ghép các Twist zero bằng payload.

Không đổi watchdog **300 ms**, emergency-stop **0,85 s**, heartbeat abort **250 ms**, policy window **0,8 s**, hoặc stopped-state dwell **0,20 simulation s**. Không thay QoS, executor, checkpoint, source mô hình hoặc Overleaf.

## Lỗi readiness đã xác định

PPO `ppo_01` trước bản sửa handoff PASS: 11 nonzero final commands, ground-truth displacement 5,304 mm, stop Gazebo/odometry 7,436/27,082 ms. Khoảng cách đích tăng từ 3,551056 lên 3,551555 m; đây là smoke movement, **không phải navigation success**.

SAC `sac_01` kế tiếp FAIL trước arm. Supervisor và native trace cho thấy:

| Sự kiện | Monotonic s |
|---|---:|
| Supervisor readiness được observer nhận là hợp lệ | 24181,934685 |
| Native arm client hoàn tất read-only warmup | 24182,247861 |
| Supervisor đánh giá explicit arm | 24182,303659 |
| Scan cuối trong supervisor, stamp sim 2,55 s | 24181,869303 |

Readiness tới arm trễ **368,974 ms**, gồm warmup **259,882 ms**. Scan đã cũ **434,356 ms** khi arm; downstream status chỉ cũ 35,845 ms. Hai supervisor decisions kề trước/sau arm ghi cùng scan timestamp. `can_arm()` bắt buộc từ chối dữ liệu quá 300 ms. Có 253 final commands đều zero, không watchdog expiry, không downstream arm; supervisor từ chối đúng. Phân tích máy đọc: `sac_01/prearm_failure_analysis.json`.

Harness đặt warmup sau kiểm tra readiness cuối. Đã chuyển toàn bộ chuẩn bị native client lên trước vòng kiểm tra freshness cuối; vẫn một explicit arm, không retry/auto-arm. `prearm_sequence.json` ghi thứ tự thật. Phiên zero sau sửa xác nhận ready client trước final readiness và arm được chấp nhận sau khoảng 13 ms; tuy nhiên phiên đó FAIL vì heartbeat, giữ riêng bên dưới.

LiDAR observer Gazebo/ROS trong lượt SAC có max receipt gaps 593,016/560,806 ms. Cả hai callback ở cùng process Python observer: đó chưa phải timestamp publication trong sensor. Không quy hết gap cho Gazebo rendering, bridge hoặc GIL. Nguồn sâu hơn của gap còn chưa được cô lập.

## Lỗi handoff heartbeat đã đo trực tiếp

`zero_after_order_01` FAIL sau arm vì heartbeat main thread bị gián đoạn khoảng 416 ms. Có 121 final commands đều zero, max command lease age 127,130 ms, không watchdog expiry. Independent guard chốt E-stop. Đây là heartbeat 250 ms của harness, tách khỏi watchdog command lease 300 ms. Lượt này chưa có timing từng operation nên không quy toàn bộ khoảng trống cho fsync.

Đã thêm đo wall-time và thread CPU-time trong bộ nhớ, xuất sau stop/cleanup. `zero_timed_handoff_01` PASS: synchronous diagnostic receipts 13–25 ms mỗi lần, heartbeat gap max 107,635 ms. Low CPU time không phân biệt được I/O wait, lock wait và OS scheduling. Bản ghi timing trong bộ nhớ không được bảo đảm tồn tại sau SIGKILL; raw guard/watchdog có log riêng.

Chuyển riêng diagnostic receipts sang writer bất đồng bộ; arm token và các heartbeat/stop triggers vẫn thuộc control path. Fault injection dùng clock có kiểm soát xác nhận pause đồng bộ 330 ms làm hết lease; writer bị giữ không chặn main tiếp tục refresh. Writer lỗi, duplicate receipt hoặc thiếu export làm toàn run FAIL, không bị bỏ qua. Snapshot payload được sao chép trước enqueue; file cũ không bị thay.

`zero_async_receipts_01` PASS: metadata enqueue 0,130–0,316 ms; writer vẫn mất 20–26 ms để ghi, tách khỏi main; heartbeat gap max 79,530 ms. SAC `sac_async_receipts_01` PASS bounded 0,8 s, dừng Gazebo/odometry 52,823/81,764 ms. Nhưng PPO kế tiếp `ppo_async_receipts_01` vẫn FAIL và cho **bằng chứng nhân quả cụ thể hơn**:

| Sự kiện | Monotonic ns / độ dài |
|---|---:|
| Heartbeat tốt cuối bắt đầu | 25326723023148 |
| `fsync(arm_token)` bắt đầu | 25326791955271 |
| `fsync(arm_token)` kết thúc | 25326969168551 |
| Thời gian trong lời gọi fsync | **177,213 ms wall / 2,477 ms thread CPU** |
| Refresh kế tiếp bắt đầu, lease age | 25326970141144 / **247,118 ms** |
| Refresh kết thúc và bị từ chối, lease age | 25326998095733 / **275,073 ms** |

Guard phát hiện hết lease trước khi refresh hoàn tất. Native service và watchdog thực tế đã arm ở 25326974590434 ns, trong khi biến `downstream_armed` của harness chưa cập nhật: cờ local false không phải bằng chứng controller chưa arm. Có **một final nonzero command**, nhưng các watchdog pose/target samples quan sát đều zero target và pose không đổi; không đủ bằng chứng moving-stop để gọi PASS. Run giữ **FAIL**. Raw causal timeline: `ppo_async_receipts_01/heartbeat_fsync_causal_timeline.json`. Không chạy scenario tiếp theo trước khi sửa và zero-qualify lại.

Lời gọi fsync trên main tiêu tốn phần lớn budget còn lại: đây là vị trí trì hoãn được chứng minh cho lượt mới. Không tách được trong kernel phần I/O wait và descheduling; không gán cho một lỗi phần cứng cụ thể. Repo/evidence thực nằm trên ext4 `/dev/sdd`, không phải mount p9 trong lượt này.

## Sửa live arm token

`arm_handshake.publish_arm_token()` ghi đủ `arm\n`, đóng file rồi atomic rename, không fsync. Token chỉ là control state trong một phiên, dùng bởi đúng native client đã kiểm tra boot/process/epoch và một output directory mới. Sau reboot mọi authorization phải mất hiệu lực; persist token qua mất điện không phải một quyền được phục hồi. Diagnostic receipts vẫn được writer ghi durable, native arm/watchdog events vẫn có trace độc lập.

Giữ format token, single-use handshake và các gate. Thêm refresh heartbeat trước token; nếu lease đã mất hoặc final-command deadline sắp hết thì dừng, không phát token và không retry arm. Unit tests kiểm tra complete-before-visible, không fsync, partial write không thành final token, và token cũ được bảo toàn.

Regression bản sửa cuối: **421 pytest PASS**, một warning Axes3D; hai ROS package build PASS; py_compile và git diff --check PASS. Lệnh và exit code ở `prearm_order_correction/regression_live_arm_token/`.

## Kết quả bản live-token

- `zero_live_arm_token_01`: PASS, 121 final commands đều zero, max lease age 107,267 ms, raw audit PASS.
- `ppo_live_arm_token_01`: PASS bounded 0,8 s, 7 final nonzero commands, measured motion; stop Gazebo 41,396 ms / odometry 212,948 ms; max lease age 119,655 ms. Không tới đích.
- `sac_live_arm_token_01`: PASS bounded 0,8 s, 9 final nonzero commands, measured motion; stop Gazebo 25,000 ms / odometry 193,478 ms; max lease age 143,902 ms. Không tới đích.

## Reliability và blocker còn lại

Batch `reliability_live_arm_token/` dừng ở phiên 4: **3 PASS / 1 FAIL / 6 NOT RUN**. Không auto-retry. Phiên 4 có 92 final commands đều zero, pose/targets giữ zero; runtime trả exit 0 và result.json ghi PASS, nhưng auditor độc lập từ chối vì thiếu `watchdog.jsonl.summary.json`. `simulation.cleanup.json` xác nhận SIGINT gửi cả process group, rồi SIGTERM, cuối cùng SIGKILL tới Gazebo/watchdog PID **23850**. Không có bằng chứng writer đã drain/join. Original result.json không sửa; overall qualification của phiên là **FAIL về teardown/evidence completeness**, không được cộng thành 4 PASS.

Đã sửa acceptance trong harness: thiếu summary, sai PID/boot/counter, record bị drop, hoặc simulator cần SIGTERM/SIGKILL đều làm kết quả cuối FAIL. Unit tests dùng artifact hợp lệ, thiếu summary, forced teardown và dropped records. Chưa chạy lại integration sau sửa acceptance; không thay đổi cleanup chỉ để có một kết quả xanh.

Cơ chế dừng hợp tác đã có ở fixture B1b khác: `FixtureShutdown` nhận Transport request và emit Stop từ simulator update thread; verifier đợi đúng PID exit trước khi signal launch owner. World validation hiện không có helper này và harness hiện vẫn dùng generic group shutdown. Có thể tái sử dụng đường lifecycle đã kiểm chứng; việc tích hợp vào profile validation còn **NOT RUN**. Nguyên nhân thread cụ thể khiến Gazebo không thoát ở phiên 4 chưa có stack, nên không gọi đó là mutex deadlock đã chứng minh.

**Gate reliability hiện BLOCKED**, chưa có 10/10 trên profile validation cuối. Các smoke motion và stop PASS ở trên là kết quả riêng của đúng fingerprint đó, không thay thế reliability hoặc teardown acceptance.

## Quyết định và giới hạn

Đã xác định/sửa hai cơ chế mới: readiness hết hiệu lực trong bước chuẩn bị client, và fsync arm token làm trễ main heartbeat. Chưa tuyên bố lỗi lịch sử watchdog 304,510 ms, publish 318,592 ms hoặc rclpy RuntimeError đã có nguyên nhân xác định. Các FAIL và trace gốc giữ nguyên.

Goal navigation, Nav2 loaded-profile qualification, benchmark Stage C và release assessment chưa được nghiệm thu bởi các smoke này. Không suy ra thành công tới đích hoặc tỷ lệ benchmark. Cổng hoàn tất cần dùng kết quả mới nhất theo đúng source fingerprint, không dùng một lần PASS để thay các bước còn thiếu.

## Regression sau kiểm tra finalization

425 pytest PASS, hai ROS packages build PASS, py_compile và git diff --check PASS, exit 0. Raw commands/exit codes: prearm_order_correction/regression_trace_completion/. Tích hợp Gazebo sau bổ sung acceptance finalization là NOT RUN: batch đã dừng ở lỗi bắt buộc và chưa sửa lifecycle. Không coi kết quả 421-test của variant trước là kết quả regression cuối.

Run 04 có runtime exit 0 và original result PASS nhưng strict audit FAIL do missing summary/forced teardown. strict_failure_classification.json ghi cả hai nhãn theo đúng ý nghĩa, không sửa result.json gốc. Sáu phiên còn lại NOT RUN. Các raw events, CSV, action/checkpoint identities và successful/failed attempts đều được giữ.

NumPy/OpenCV startup diagnostic được giữ trong worker.log: optional Atari-wrapper import cv2 gặp ABI warning với NumPy 2.5.4 rồi SB3 tiếp tục; model vẫn load và inference applied trước/ngoài lỗi handoff. Không dùng warning đó làm nguyên nhân fsync hoặc arm refusal, không thay môi trường chỉ để làm sạch log.


## Cập nhật hiện hành — shutdown và sender timer gap, 2026-12-08

**B1b vẫn BLOCKED vì runtime trước arm; shutdown đã qua10/10 zero-only.** Tái sử dụng Stop từ update thread cho validation model, pidfd chờ server exit, writer summary bắt buộc.1279 final commands của batch đều zero, max lease149.276ms, không forced kill. Full regression430PASS, hai ROS package build/py_compile/diff-check PASS; first regression setup failure được giữ.

PPO kế tiếp FAIL trước arm: watchdog311.737ms; có314.861ms không gọi publish, timer gap323.198ms; lần publish kế tiếp chỉ0.417ms.376 observed final commands đều zero và pose/targets không đổi. SAC sau failure NOT RUN. Chẩn đoán no-arm với native wait và `/proc` chưa tái hiện delay; không có runtime fix được chứng minh, không dùng run khỏe để xóa failure. Historical304.510ms/318.592ms/rclpy vẫn UNRESOLVED.

[Lifecycle và10-run evidence](cooperative_shutdown_verification.md) · [Runtime diagnosis, các lỗi tooling và raw traces](runtime_prearm_stall_analysis.md). Những quyết định ở các phần dưới là lịch sử theo run/fingerprint, không thay thế cập nhật này.
