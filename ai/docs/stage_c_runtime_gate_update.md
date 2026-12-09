# Stage C-SIM — cập nhật cổng runtime và chuyển động

**Ngày:** 2026-12-07
**Branch / HEAD:** feat/gazebo-policy-adapter / 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158
**Quyết định:** Stage C-SIM vẫn **BLOCKED** ở cổng chuyển động có đo lường. Không chạy PPO, SAC, Nav2 goal navigation hoặc held-out benchmark.

## Protocol đã chốt

Giữ protocol làm việc hiện có: 300 held-out scenarios (100 open, 100 indoor, 100 narrow), 90 validation scenarios, cùng IDs cho các phương pháp; goal radius 0.25 m, hold 1.0 simulation second, timeout 120 simulation seconds. Đây là protocol nội bộ đã chọn sau rà soát nghiên cứu; không phải acceptance specification chính thức đã được trường/capstone phê duyệt. Chi tiết và giới hạn thống kê ở [khuyến nghị tham số](stage_c_parameter_recommendation.md) và [trạng thái Stage C](stage_c_execution_status.md).

## Kết quả no-motion trên build unique_v3 hiện tại

| Run | Kết quả | Bằng chứng |
|---|---|---|
| Mặc định WSL renderer, strict zero-only pre-arm | **PASS**. Supervisor và Gazebo downstream cùng arm ở epoch 0; downstream status age tối đa 105.527 ms; 192 final commands, tất cả zero; ground-truth drift và yaw change bằng 0. ROS clock có đúng một publisher. Gazebo /lidar gap: median 109.218 ms, p90 166.633 ms, max 241.629 ms. | [Result](../evidence/stage_c_renderer_default_zero_prearm_20261207_02/run_output/result.json), [scan](../evidence/stage_c_renderer_default_zero_prearm_20261207_02/run_output/gazebo_scan_samples.csv), [watchdog](../evidence/stage_c_renderer_default_zero_prearm_20261207_02/run_output/watchdog.jsonl) |
| Mặc định WSL renderer, zero-only với independent abort guard | **PASS**. Process abort riêng được xác minh; explicit stop tạo watchdog emergency_stop, Gazebo E-stop service trả về data: true; không có nonzero final command hay chuyển động. Downstream status age tối đa 105.582 ms. /lidar gap max 285.814 ms ở Gazebo và 284.011 ms ở ROS. | [Result](../evidence/stage_c_renderer_default_abort_zero_20261207_01/run_output/result.json), [abort events](../evidence/stage_c_renderer_default_abort_zero_20261207_01/run_output/independent_abort_events.jsonl), [watchdog](../evidence/stage_c_renderer_default_abort_zero_20261207_01/run_output/watchdog.jsonl) |

Cả hai run dùng cùng build/install stage_c_20261207_uniquev3_build01, manifest v3, world hash db9984c81871c3633d7188de162a06162e35dad56f5f9da73222112772923910, WSL boot ID ea28c212-0d30-44cc-b9fd-3ed571f00fdf, và GALLIUM_DRIVER unset. Renderer mặc định là Mesa llvmpipe, Accelerated: no. Mỗi run là một phiên đơn lẻ; đây chưa phải qualification 10/10.

### Lỗi gọi thử trước khi vào Gazebo

Run directory stage_c_renderer_default_zero_prearm_20261207_01 giữ nguyên một lần gọi Python bị dừng trước ROS/Gazebo vì ModuleNotFoundError: No module named gz.transport13; lần gọi đó thiếu ROS vendor Python paths và không tạo node, candidate hay velocity command. Lần zero-only PASS tiếp theo dùng đầy đủ gz_msgs_vendor và gz_transport_vendor.

Ở run _02, bên trong runner trả 0 và exit_code.txt ghi 0; outer PowerShell/WSL wrapper sau đó báo lỗi vì ký tự CR ở đối số exit. Đây là lỗi wrapper sau khi runner đã ghi kết quả PASS, không phải lỗi Gazebo. Run abort-guard tiếp theo dùng wrapper newline-normalized và process exit code 0. Raw files cho cả hai attempt được giữ riêng.

## Renderer và nhịp LiDAR

Trace stage_c_d3d12_zero_prearm_20261207_04 thất bại với scan_stale: ROS scan gap median 265.329 ms, p90 336.387 ms, max 378.696 ms; tỉ lệ mô phỏng/thời gian tường cục bộ trung vị khoảng 0.188. Scan vẫn tăng 0.05 simulation second mỗi mẫu, tức 20 Hz theo simulation time. Run này được ghi dưới cấu hình D3D12; launch log còn ghi Gazebo server thoát mã -11 trong cleanup.

Hai run mặc định llvmpipe trên cùng build hiện tại giữ /lidar gaps dưới 300 ms trong các cửa sổ đã đo, nhưng run count quá nhỏ và tải/điều kiện host không được randomized. Kết quả gợi ý renderer/runtime profile có thể ảnh hưởng real-time factor; nó **không chứng minh D3D12 là nguyên nhân duy nhất**, và không giải thích lịch sử watchdog expiry 304.510 ms hay publish 318.592 ms. Giữ các nguyên nhân lịch sử là **UNRESOLVED**. Xem [trace D3D12 zero-only](../evidence/stage_c_d3d12_zero_prearm_20261207_04/) và [renderer probe](../evidence/stage_c_d3d12_renderer_probe_20261207_01/).

## Bounded moving-stop attempt — FAIL, chưa có stop acceptance

Sau hai no-motion gate PASS, một run Gazebo duy nhất dùng xung thẳng 0.02 m/s trong 0.2 wall seconds, cùng independent abort process và giới hạn hiện hữu. Không có PPO/SAC/Nav2.

- Supervisor phát ba /cmd_vel khác zero: 0.005890, 0.012173 và 0.017566 m/s. Gazebo watchdog trajectory ghi ba mẫu wheel_targets_zero=false.
- Ground-truth pose chỉ đổi tối đa khoảng 0.0000457 m. Runner báo AssertionError('no odometry motion before fault'); nó không chứng minh được tốc độ odometry trước stop đủ để đo giảm tốc.
- Trigger monotonic 138200.049808075; watchdog vào emergency_stop tại 138200.708972651, tức 0.659165 s sau trigger. Independent Gazebo abort service trả thành công tại 138200.812533992, tức 0.762726 s sau trigger. Hai mốc nằm trong 0.85 s nhưng **không thay thế phép đo robot đang chuyển động rồi dừng**.
- Sau stop, watchdog báo wheel_targets_zero=true; không thấy nonzero wheel target tiếp tục. Không có contact được báo.
- observer_counts.odom=429, nhưng raw odometry_samples.csv và exception_stop_observation.json không được ghi trong nhánh lỗi. Vì vậy không thể công bố vận tốc/độ dời odometry hoặc stopped-state dwell cho run này.

Đây là **FAIL của phép qualification vì không quan sát đủ chuyển động tiền-stop**, không phải PASS về stopping. Không có lần motion retry nào sau đó. Bằng chứng gốc: [result/failure](../evidence/stage_c_renderer_default_motion_stop_20261207_01/run_output/result.json), [supervisor trace](../evidence/stage_c_renderer_default_motion_stop_20261207_01/run_output/supervisor.jsonl), [watchdog trace](../evidence/stage_c_renderer_default_motion_stop_20261207_01/run_output/watchdog.jsonl), [Gazebo trajectory](../evidence/stage_c_renderer_default_motion_stop_20261207_01/run_output/gazebo_trajectory.csv), [abort events](../evidence/stage_c_renderer_default_motion_stop_20261207_01/run_output/independent_abort_events.jsonl).

Không tăng thời lượng pulse, không chạy thêm scenario và không mở policy navigation sau lần này. Cần xem lại fixture/runner để định nghĩa một pulse đủ dài nhằm tạo vận tốc đo được trong envelope đã duyệt, đồng thời sửa failure artifact writer để luôn lưu odometry và commands. Sau khi review/fix, cần một safety-gate review mới trước mọi chuyển động tiếp theo.

## Stage C status

- **PASS:** offline protocol/sample-size rationale; manifest v3 QA; current default-renderer zero-only arm; zero-only independent abort service.
- **FAIL:** bounded moving-stop run không tạo chuyển động odometry đủ xác nhận.
- **BLOCKED:** B1b/C1 entry cho Stage C motion, PPO/SAC/Nav2 policy/navigation; không chạy 300 × 3 benchmark.
- **NOT RUN:** checkpoint loading trong Stage C runtime, goal success, collision/timeout benchmark, PPO/SAC comparison, C3 tuning/retraining và C4 release assessment.
- Checkpoint .zip/.pt/.pth/.ckpt/.onnx không được tìm thấy trong ~/robot_aplus_ws; kết quả tìm chỉ thấy TensorBoard webfiles.zip. Không có checkpoint hash mới được xác minh.

Regression hiện hành tham chiếu vẫn là 326 pytest PASS, hai ROS packages build PASS, compileall và git diff --check PASS trong [V3 regression record](../evidence/stage_c_finalization_20261207_01/regression_final_v3.json). Source không được chỉnh trong lượt này; regression chưa được chạy lại sau các report/evidence mới. Không commit, push, merge hay đổi main.

## Git snapshot

Working tree tiếp tục chứa các thay đổi Stage B1b/Stage C chưa commit và các evidence lịch sử. Snapshot đầy đủ sau cập nhật nằm ở [git status](../evidence/stage_c_failure_evidence_fix_20261207_01/git_status_porcelain_v1.txt); diff-stat tracked nằm tại [git diff stat](../evidence/stage_c_failure_evidence_fix_20261207_01/git_diff_stat.txt).


## Addendum — failure-evidence preservation fix (2026-12-07)

Review of the failed bounded stop showed that result.json recorded 429 odometry callbacks, but odometry_samples.csv and exception_stop_observation.json were absent. The runner gated the exception snapshot on the ROS observer thread still being alive and wrapped the full artifact batch in one broad exception handler that suppressed write errors. The available record does not establish which condition caused the missing files, so the measurement gap remains unexplained.

The runner now attempts the exception snapshot whenever an observer exists, records observer-thread liveness, and writes odometry, final-command and watchdog traces independently with exclusive file creation. An existing file is preserved; each write outcome is returned in the failure result. This is an evidence-capture correction only. It does not change pulse limits, command limits, watchdog behavior, or stopping acceptance.

- Focused failure-evidence tests: **3 PASS**.
- Current full pytest: **329 PASS**.
- compileall: **PASS**.
- Fresh ROS build using system Python: **2 packages PASS** (robot_aplus_description, robot_aplus_simulation).
- git diff --check: **PASS**.
- No Gazebo runtime rerun was made after this code change.

The earlier moving-stop result remains **FAIL**. The run produced three nonzero final-command publish calls (0.005890, 0.012173 and 0.017566 m/s) and three nonzero wheel-target samples. Trigger-to-watchdog emergency-stop was 0.659165 s; trigger-to-independent-abort service completion was 0.762726 s. Gazebo pose changed at most 0.00004562 m from the recorded initial pose. The observed assertion was the odometry motion precondition; because the raw odometry series was not persisted in this run, the odometry trace cannot be reconstructed. The stop verifier also requires odometry velocity at or above 0.005 m/s (or angular velocity at or above 0.015 rad/s) in its 150 ms pre-trigger window. The run therefore supplies no measured deceleration or stopped-state dwell acceptance.

The detailed odometry series for that failed run is unavailable; 429 callback count is not a substitute for recorded values. No additional movement or policy navigation was attempted. B1b/C1 remains **BLOCKED**; PPO, SAC, Nav2 goal navigation and the held-out benchmark remain **NOT RUN**. Historical watchdog expiration 304.510 ms and 318.592 ms publish latency remain **UNRESOLVED**.

Verification commands, exact outcomes and the working-tree snapshot are in [failure-evidence remediation evidence](../evidence/stage_c_failure_evidence_fix_20261207_01/).
