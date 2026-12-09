# Khắc phục xung đột đồng bộ thời gian WSL và tái kiểm định B1b

**Cập nhật 2026-12-08.** Lỗi cấu hình đồng hồ WSL đã được đo trực tiếp và sửa. Qualification hiện tại: **10/10 zero-only PASS**, bounded arc/PPO/SAC có chuyển động và dừng PASS, mất LiDAR/treo inference/correlated E-stop PASS. Đây là nghiệm thu đường tích hợp có giới hạn trên hai profile được ghi rõ; chưa chứng minh hoàn thành điều hướng đến goal hay benchmark Stage C.

## Phát hiện được xác nhận

Máy chạy WSL 3.0.5.0, kernel 6.18.58.1-microsoft-standard-WSL2, Ubuntu 24.04, ROS Jazzy, Gazebo Harmonic 8.15.0. Hyper-V implicit time sync đã bật (`timesync_implicit=Y`) trong khi `systemd-timesyncd.service` của Ubuntu cũng active/enabled. Dmesg giữ các bản ghi “Time jumped backwards”. Clocksource là `tsc`.

Phép đo độc lập dùng Windows high-resolution QPC và một C probe thường trú trong WSL. Mỗi snapshot Linux nằm giữa request/response QPC, ghi `CLOCK_MONOTONIC`, `CLOCK_MONOTONIC_RAW`, `CLOCK_REALTIME`, boot ID và `adjtimex(modes=0)` chỉ đọc. So sánh **khoảng thời gian**, không trừ các timestamp khác clock origin. Host interval bounds từ round-trip được giữ trong analysis JSON.

| Cửa sổ thực đo | Windows QPC | WSL MONOTONIC | Sai lệch tốc độ |
|---|---:|---:|---:|
| Trước sửa, 65 samples | 64.792384 s | 62.778864 s | −31,076.49 ppm, khoảng −3.108% |
| Sau settling, 90 samples cuối | 90.075712 s | 90.077229 s | +16.85 ppm |
| Trong qualification/motion, 365 samples | 368.383076 s | 368.403986 s | +56.76 ppm |
| Trong fault fixtures, 365 samples | 368.325622 s | 368.347705 s | +59.95 ppm |
| Fault/regression window cuối, 857 samples | 866.734711 s | 866.823594 s | +102.55 ppm, khoảng +0.0103% |

Baseline có tick=9167 và 10000 microseconds; một khoảng 10 s bị chậm khoảng 8.33%. MONOTONIC_RAW khớp host khoảng −32.44 ppm trong baseline, khác biệt lớn với MONOTONIC. Cùng boot và cùng tên CLOCK_MONOTONIC chỉ chứng minh các timestamp có thể đặt trên cùng timeline; **không chứng minh tốc độ timeline đúng với giây vật lý**. Các phép đo cũ chưa có host calibration phải được đọc với giới hạn này.

Trong cửa sổ cuối, tick có 10001 và 10008, các đoạn 10 s đo sai lệch từ −71.11 tới +404.59 ppm; toàn khoảng +102.55 ppm, host RTT lớn nhất 5.837 ms. Những điều chỉnh nhỏ đó không tương đương tick9167 của baseline. Không đổi clocksource để cố làm số liệu đẹp hơn.

## Bản sửa có kiểm soát

Chỉ thay cấu hình môi trường:

```bash
sudo systemctl disable --now systemd-timesyncd.service
```

Dịch vụ hiện inactive/disabled; Hyper-V implicit synchronization giữ nguyên. Không đổi clocksource, không gán tay giờ/tick/frequency, không reboot WSL, không dừng Docker hoặc các observer cũ, không cài lại Python/ROS/Gazebo. `environment_change.json` ghi command, exit0, boot ID, timestamps và xác nhận không có controller hoạt động khi thay đổi. Cấu hình/service/dmesg/process snapshots trước sửa được giữ.

Ubuntu giải thích NTP trong guest có thể xung đột với Hyper-V và khuyến nghị tắt `systemd-timesyncd` trên Ubuntu 24.04 khi dùng implicit sync: [Ubuntu WSL time synchronization](https://ubuntu.com/wsl/docs/stable/explanation/time-sync/). Triệu chứng WSL3.0.5/kernel này cũng có trong [WSL issue42426](https://github.com/microsoft/WSL/issues/42426); issue chỉ là bằng chứng hỗ trợ, phép đo tại máy này mới là căn cứ kết luận. Không coi PR upstream là bản nâng cấp đã cài.

Đây là xác nhận một **lỗi cấu hình môi trường và tốc độ đồng hồ**. Không đủ dữ liệu hồi tố để khẳng định lỗi này gây từng watchdog304.510ms, publish318.592ms hoặc rclpy RuntimeError. Ba historical root causes đó vẫn **UNRESOLVED**. Sau sửa không tái hiện chúng trong các lượt dưới; không dùng PASS mới để relabel FAIL cũ.

Sau khi dừng service vẫn có một đoạn settling khoảng30s với tick9167 và UTC được đồng bộ lại khoảng74s. Đã giữ toàn bộ `after_settling` và chỉ mở verification sau cửa sổ ổn định90 samples; không loại đoạn xấu khỏi raw trace. Cấu hình thay đổi persisted bằng disable; hành vi sau một lần Windows/WSL reboot mới **NOT RUN**.

Lệnh đảo ngược được lưu để phục hồi cấu hình có chủ đích:

```bash
sudo systemctl enable --now systemd-timesyncd.service
```

Không tự chạy lệnh này vì có thể tái lập xung đột đã đo. Mọi lần mở một profile chạy mới cần kiểm tra lại service, boot/time domain và nguồn clock. Script `verify_clock_profile_v2.py` kiểm tra môi trường trước từng run; host-calibration trace mới là bằng chứng tốc độ độc lập.

## Các lỗi tooling được giữ nguyên

- Batch thử đầu `zero_01` PASS; `zero_02` bị guard sai từ chối tick10001 **trước runtime**, tám lượt còn lại NOT RUN. `zero_qualification_outcomes.json` giữ nguyên FAIL. Guard mới kiểm tra effective rate (`tick` và scaled frequency, HZ100), không yêu cầu tick đúng10000 tuyệt đối. Bảy case normal/bad và ba malformed cases PASS trong `clock_profile_contract_validation.json`. Screen môi trường0.1% không thay các giới hạn motion300ms/.85s.
- `arc_01` nhập duration0.8s trong khi synthetic harness giới hạn0.5s: bị từ chối trước simulator, arm và chuyển động. `arc_02` dùng đúng giới hạn0.5s hiện hữu. Không relabel `arc_01`.
- `fixture_preflight_01` partition prefix sai, bị từ chối trước runtime. Sửa prefix launcher, `fixture_preflight_02` mới được dùng làm receipt cho profile diagnostic bridge.
- Auditor E-stop v1 nhầm timestamp trace callback với mẫu Clock::now lấy sau trace; source `OnStopEvent` lines312–314 chứng minh hai event khác nhau. v2 dùng nhầm key worker-cap cho synthetic run. Mọi failure/script được giữ; v3 kiểm tra đúng thứ tự timestamp và đúng schema. Không sửa raw run hoặc stop threshold.
- Lỗi UNC script execution-policy được giữ ở lượt đo ban đầu; execution policy không thay đổi. Script do tác vụ tạo được chạy từ local Temp.

## Bounded qualification trên cấu hình đã sửa

Profile validation-world dùng stock ROS Jazzy bridge và command bridge UDP loopback cô lập, world `open-validation-00-00`, LiDAR20Hz; profile fault-fixture dùng diagnostic bridge hiện có và `motion_safety_fixture`. Hai profile có receipt/hash riêng, không trộn các lượt thành một batch. Production source không thay đổi giữa các lượt qualification này; source và mapped plugin hashes được auditor đối chiếu lại.

### Startup, ownership và zero-only

`qualified_zero_01`…`qualified_zero_10`: **10PASS / 0FAIL / 0NOTRUN**. Tổng1237 final commands, toàn zero; max watchdog lease age143.537ms. Mỗi lượt explicit arm đúng một lần, source downstream status fresh/cùng epoch, xác minh owner GID/PID/start/boot và một nguồn clock. E-stop/abort được quan sát, không tự arm lại. Gazebo dừng hợp tác từ update thread, writer joined/completed, dropped=0, không forced SIGTERM/SIGKILL.

Profile fault-fixture có preflight riêng `fixture_preflight_02`: zero-only arm1s, native independent abort/readiness, publisher ownership và fresh sensors PASS. SAC `fixture_policy_readiness_01`:17 candidates,4 nonzero candidates, **0 arm operations, toàn final commands zero**, trace complete, no expiry. Đây là disarmed readiness, không phải motion acceptance.

### Chuyển động thực và stop

Caps giữ `.02 m/s`, `±.04 rad/s`. Synthetic validation arc `.5s`; policy windows tối đa`.8s`. Mọi kết quả dưới có nonzero final command và displacement từ Gazebo/odometry, không chỉ command log.

| Run | Cơ chế dừng được xác minh | Gazebo | Odometry | Kết quả |
|---|---|---:|---:|---|
| arc_02 | Scheduled stop, bounded synthetic arc | .016734 s | .019163 s | PASS |
| ppo_01 | Policy command deadline | .034992 s | .207192 s | PASS |
| sac_01 | Policy command deadline | .026390 s | .207634 s | PASS |
| fixture_moving_stop_01 | Correlated immediate E-stop request | .010532 s | .033138 s | PASS |
| fixture_bounded_navigation_01, SAC | Correlated immediate E-stop request | .026012 s | .053767 s | PASS |
| fixture_timeout_01, SAC | Inference worker SIGSTOP → stale_command | .197447 s | .241749 s | PASS |
| fixture_sensor_loss_01, PPO | LiDAR bridge SIGSTOP → stale_feedback | .289301 s | .360209 s | PASS |

Limit không đổi: `.85s` tính từ actual triggering event tới onset của stopped interval được xác minh bằng dữ liệu về sau; cả linear/angular phải ổn định, odom `|v|≤.003m/s`, `|w|≤.005rad/s`, window≥`.20 simulation s` và≥4 samples. Ground truth yêu cầu zero wheel targets, drift≤.6mm và yaw change≤.001rad trong window. Residual displacement≤.04m và residual rotation≤.03rad. Không cộng thời gian quan sát dwell thành stopping latency; simulation time và monotonic wall time ghi riêng.

Stop request SAC: trigger32862.527334443; callback trace32862.534171413; status/latch timestamp32862.534226; ground stopped32862.553346; odom stopped32862.581101581. Cùng boot, receipt của event `sac-bounded_navigation-49960` đến **trước** stopping. Native abort dự phòng được chuẩn bị trước arm và chỉ can thiệp sau các stopped timestamps này. Không gán việc chờ lease hoặc abort muộn thành E-stop thành công.

Faults inference/LiDAR đều có zero decision và actual stop **trước** independent fallback. Fault được nhả chỉ sau latch E-stop; dữ liệu phục hồi nhưng không automatic re-arm/nonzero command. Epoch không đổi ngoài dự kiến. Chưa lặp lại supervisor/command-bridge termination từ nonzero trên clock profile mới; các phép thử lịch sử được giữ, không cộng thành kết quả fresh.

Thời lượng SAC trực tiếp `.789024s`; goal distance`.8→.796637m`. **Goal chưa đạt.** PPO/SAC trên validation world khởi tạo goal nằm sau-trái, chuyển động forward vài mm làm goal distance tăng nhẹ; không kết luận thuật toán điều hướng thất bại/thành công từ window này. Chính sách nhận11D observation, candidate/final command, trace/hash đầy đủ nhưng đây vẫn là smoke/fault qualification.

## Causal limits và overhead

Native diagnostic trước sửa đã định vị GIL wait rồi runnable scheduling delay trên một khoảng publisher gap, bằng PID/TID map xác minh và CPython ELF/layout. Đây phân biệt được blocked và runnable ở run đó; không chứng minh nguyên nhân của các run historical khác. Detailed diagnostic probe ghi5ms deadline, GIL holder dưới mutex, wall/CPU time; không patch ROS/Python cài đặt. Những preload probe chỉ ở diagnostic copies, không được dùng trong production qualification/motion.

Native bridge callbacks, supervisor actual publish call/return, watchdog receive→lease refresh và writer completeness được audit. Twist vẫn không có per-message ID: chỉ so sánh timestamp windows/local sequences; không ghép zero payload thành exact end-to-end message identity. Không chạy lại bridge investigation đã hoàn tất. Host reference probe chỉ đọc1Hz; chưa có randomized A/B overhead study trong môi trường đã sửa, không tuyên bố overhead bằng zero hoặc bảo đảm hard real-time trên Windows/WSL.

## Regression hiện tại

`bash ai/evidence/wsl_clock_rate_recovery_20261208/run_regression.sh` dùng `/usr/bin/python3`, existing ai_source venv dependencies qua PYTHONPATH và overlay đã có; không cài mới. Tất cả command/exit/duration được giữ trong `regression/*.result.json`.

- **PASS430 pytest**,1 warning Matplotlib Axes3D unavailable; không loại test. Log `regression/pytest.stdout`, JUnit `pytest.xml`.
- **PASS hai ROS packages**: `robot_aplus_description`, `robot_aplus_simulation`, existing build/install roots; `regression/ros_build.*`.
- **PASS py_compile67 files** trong `ai/src` và `ai/scripts`; command đầy đủ trong `regression/all_python_compile.json`.
- **PASS git diff --check**, kiểm tra cuối sau reports được lưu riêng.
- **NOT RUN** restart Windows/WSL để kiểm tra persisted environment, prolonged navigation, held-out benchmark, training/tuning, physical hardware.

## Quyết định và phạm vi còn lại

**Runtime startup/pre-arm blocker của profile hiện tại đã được gỡ theo bằng chứng đo và qualification10/10.** Đủ bằng chứng cho bounded policy motion và fault cases liệt kê ở đây; chưa phải đóng toàn bộ B1b/Stage C hoặc chứng nhận mọi laptop load. Trước khi mở dài hơn/caps/world/bridge/renderer khác, cần fresh profile-specific gates và chứng minh fallback nonzero trên clock profile hiện tại. Không tự coi các lần smoke là goal completion.

Historical304.510ms/318.592ms/rclpy riêng lẻ vẫn UNRESOLVED; không còn dùng timestamp chưa calibrated để khẳng định blocking mechanism. Không tự patch DDS, đổi QoS/executor hoặc nới watchdog để che lịch sử. Simulator/ROS crash, missing trace hoặc safety trigger ngoài fault dự kiến vẫn làm run FAIL và dừng mở rộng.

Raw root: `ai/evidence/wsl_clock_rate_recovery_20261208/`, gồm `before/after_settling/verified_runtime/fault_runtime/active_verification.*`, `current_verification_summary.json`, từng run/CSV/trace/receipt, checkpoint SHA trong run_config/result và current Git snapshot. Source/doc changes từ các lượt trước vẫn chưa commit; không push/merge/main/Overleaf/checkpoint edits.
