# Nav2 — kiểm định delivery margin (2026-12-09)

## Phạm vi và quyết định hiện tại

Cấu hình ứng viên đã qua zero-only, moving-stop và Nav2 validation pilot 5/15/60 giây. Chưa tuyên bố hoàn thành goal hoặc benchmark. Episode validation 120 simulation seconds đã FAIL ở verifier float boundary; xem addendum cuối. Raw failure được giữ và không được tính là goal success.

Mục tiêu là sửa quan hệ giữa producer expiry và consumer freshness, không nới downstream safety. Không chỉnh model checkpoint, reward, hyperparameter học hay dữ liệu lịch sử.

## Cấu hình

- Baseline: `nav2_params.runtime_v4.yaml`, SHA-256 `d7c4148128d1c6b491b32549a7cac5d9739293b4617ea451243bbd4a078cfbd3`.
- Candidate: `nav2_params.delivery_margin_candidate.yaml`, SHA-256 `d04148c6e66a107c56e7fbe0a12ff20ad455b111d4b425102a82ecb69b159071`.
- Chỉ khác `velocity_smoother.ros__parameters.velocity_timeout`: **0.3 → 0.2 ROS simulation seconds**.
- Adapter giữ source-age limit **0.3 simulation seconds**. Watchdog giữ **0.3 monotonic wall seconds**; stop acceptance giữ **0.85 monotonic wall seconds**. Không trừ timestamp giữa các clock domains.
- Source stamp vẫn được giữ từ input; không bật stamp rewriting, không bỏ qua stale zero hoặc tự re-arm.
- Bản YAML đóng băng cũ không bị sửa. Receipt so sánh semantic toàn bộ YAML: `candidate_configuration_receipt.json`.

Giảm upstream timeout dành tối đa 0.1 simulation seconds cho output delivery/processing trước consumer deadline. Đây là giới hạn thiết kế, không phải bảo đảm scheduler hoặc transport luôn nằm trong budget. Nếu delivery vượt budget, adapter vẫn từ chối và hệ thống phải fail-closed.

## A/B component fixture

Thực thi smoother và collision monitor đã cài, dùng scan tổng hợp, clock riêng và topic chẩn đoán. Không có actuator trong fixture. Delay được chèn bằng monotonic clock; simulation clock được fixture cập nhật gần wall-rate. Các con số source age là simulation seconds, không được áp trực tiếp cho Gazebo có RTF khác.

| Producer timeout | Delay chèn | Kết quả |
|---|---|---|
| 0.3 sim s | 0.1 wall s | 6 outputs; 4 accepted, 2 stale rejected; max source age 0.389205 sim s |
| 0.2 sim s | 0.1 wall s | 4 outputs; 4 accepted; max source age 0.291623 sim s |
| 0.2 sim s | 0.2 wall s | 4 outputs; 2 accepted, 2 stale rejected; max source age 0.388669 sim s |

Tất cả output fixture bằng zero; mọi child process thoát 0. Fault-injection PASS có nghĩa là rejection đúng kỳ vọng, không có nghĩa transport delay được chấp nhận. Một invocation đầu gõ sai tên option và bị argparse từ chối trước startup; lần đúng được ghi riêng, không có simulation/actuator trong attempt đó.

Bằng chứng xác nhận producer expiry trùng consumer deadline không dành margin cho output cũ đang trên đường truyền. Nó không chứng minh delay 100 ms đã xảy ra ở run lịch sử. Raw run cũ thiếu emission timestamps từng stage nên nguyên nhân chính xác command age 316 ms vẫn **UNRESOLVED**. Hai lỗi lịch sử watchdog 304.510 ms và publish 318.592 ms cũng không được tuyên bố đã sửa bởi thay đổi này.

## Kiểm định Gazebo theo từng gate

Mọi run dưới đây dùng source fingerprint `aafeceb0c4b95d5acc3ed02f0dbea8a04a8c99ffd626111ce4cb23e2ffd70fd3`, lifecycle overlay đã pin và independent abort. Chỉ chạy bước tiếp theo sau khi đọc PASS, ownership và stop evidence của bước trước.

| Run | Kết quả / phạm vi |
|---|---|
| full_zero_candidate | PASS: explicit arm/stop; 400 final commands zero; max watchdog source status age 52.918 ms wall; container exit 0. |
| arc_stop_qualification | PASS: 1.5 wall s synthetic pulse ở 0.07 m/s, 0.15 rad/s; Gazebo stop 0.007904 s, odometry 0.173012 s; post-stop travel 0.561/0.910 mm (GT/odom). |
| nav2_validation_pilot5 | PASS smoke: có chuyển động; GT goal distance 6.161169 → 6.156113 m; stop 0.025166/0.086430 s; 0 command rejection; container exit 0. |
| nav2_validation_pilot15 | PASS smoke: GT goal distance 6.161169 → 6.122805 m; stop 0.031904/0.059936 s; 0 command rejection; container exit 0. |
| nav2_validation_pilot60 | PASS smoke: GT goal distance 6.161169 → 5.986385 m; stop 0.059155/0.066354 s; 0 command rejection; container exit 0. |

Zero và arc dùng open-validation-00-00. Nav2 pilots dùng **open-validation-00-06**, cùng world nhưng hướng đầu gần hướng goal (lệch khoảng 0.3505 rad); chọn để bắt đầu pilot có kiểm soát, không phải sampling ngẫu nhiên hay held-out performance estimate.

Pilot outcomes đều là `pilot_window_elapsed`, không goal completion. Không cộng các pilot thành nhiều benchmark successes. Bảng stop luôn theo thứ tự Gazebo/odometry; 0.85 s giữ nguyên. Không dùng zero-only test làm bằng chứng moving-stop.

## Regression và provenance

- Full pytest: **760 passed, 3 warnings**, 41.92 s, exit 0.
- Hai ROS package build: **PASS**, 2 packages finished, 1 min 13 s.
- compileall và diff-check: **PASS**, explicit exit 0 trong các file receipt.
- Source/runtime guards từ lần sửa trước vẫn áp dụng; không có commit/push/merge/main/Overleaf changes.
- Các plan/attempt lỗi cũ vẫn được giữ. Candidate chưa tự động thay runtime_v4 hoặc mở lại plan v9.
- Raw logs, trajectories, commands, clocks, source snapshots và launcher scripts: `ai/evidence/nav2_delivery_margin_20261209/`.

**Chưa đủ để đóng Stage C.** Cần kết quả episode đầy đủ, phân tích hiệu quả Nav2, freeze/review runtime mới và hoàn thành benchmark còn thiếu. Việc 5/15/60 s hoạt động không giải thích ngược lại một historical failure thiếu trace.


## Kết thúc episode đầy đủ và sửa verifier boundary

Episode `nav2_validation_episode120` đã kết thúc **FAIL** ở verifier, không phải goal success:

- 5,474 Nav2 inputs; **0 command rejection**. Native watchdog có một `episode_timeout`, không có lease-expiration event.
- Ground-truth path length quan sát cuối 0.865670 m; goal distance còn 5.355502 m. Không đạt goal 0.25 m.
- Nav2 container exit 0 và cleanup sạch.
- Nguyên nhân FAIL đã tái hiện chính xác: trace `armed.sim_ns=7948000000`, `episode_timeout.sim_ns=127948000000`; chênh **120000000000 ns**. Hàm verifier cộng float `7.948 + 120.0 = 127.94800000000001` và từ chối status `127.948`.
- Vì vậy watchdog đã thực thi đúng 120 s; kết quả FAIL vẫn được bảo toàn. Không đổi artifact gốc thành PASS/timeout hợp lệ.

Bản sửa `stage_c_episode.py` so sánh integer nanoseconds, chuyển từng thành phần sang ns trước khi cộng. Không tăng tolerance, không giảm timeout và không đổi watchdog C++. Đồng thời reject status timestamps không finite và tham số timeout/age không dương.

Unit regression chứa đúng boundary raw run: một ns trước deadline phải reject, đúng deadline và một ns sau phải accept; NaN/Inf status timestamps phải reject. 29 focused timeout/arm tests PASS.

`timeout_boundary_offline_replay.json` là derivative replay, không phải runtime rerun:
- corrected timeout-status validation PASS;
- cùng stopping helper đo **0.020883 s Gazebo / 0.020977 s odometry** từ native episode-timeout event, có pre-trigger movement và stopped dwell;
- không final nonzero command receipt sau event;
- raw `result.json` giữ FAIL, vì verifier phiên gốc đã abort trước khi hoàn tất normal evidence finalization.

Runtime sau integer-time fix **NOT RUN trong vòng chẩn đoán này**. Không chạy thêm motion sau mandatory failure. Hai gói ROS build đã PASS trước Python-only boundary fix; source C++/launch không thay đổi bởi fix này. Full regression sau fix được lưu ở `boundary_fix_pytest.log/.xml` và exit receipt riêng; phải xem kết quả terminal, không tái sử dụng 760-test count trước fix.

Cần tiếp tục requalification cho source mới trước khi mở lại held-out benchmark. Timing correction có root cause cụ thể và replay; historical command-age failure 316 ms và các watchdog/publish failures cũ vẫn không được relabel.

### Kết quả regression terminal sau boundary fix

**766 passed, 3 warnings, 38.74 s**, pytest exit 0; compileall exit 0 và diff-check exit 0. Kết quả và hashes tại `ai/evidence/nav2_delivery_margin_20261209/verification_summary.json`. Git: branch `feat/gazebo-policy-adapter`, HEAD `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`, 20 modified và 310 untracked status entries; không commit/push/merge.
