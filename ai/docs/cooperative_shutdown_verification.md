# Kiểm định lifecycle shutdown hợp tác

## Quyết định hiện hành

Shutdown/evidence-completion gate **PASS: 10/10 zero-only** trên cùng source fingerprint. **B1b vẫn BLOCKED** sau lượt PPO kế tiếp FAIL trước arm do watchdog expired. Không chạy SAC sau failure đó. Không suy ra benchmark hoặc hoàn tất navigation từ chuỗi zero-only.

## Thay đổi và nguyên nhân

Lần `reliability_live_arm_token/zero_04` trước đây có original result PASS nhưng strict audit FAIL: Gazebo nhận group SIGINT rồi cần SIGTERM/SIGKILL; thiếu watchdog writer summary. Chưa có stack để xác định thread mắc kẹt. Hồ sơ cũ không thay đổi.

Tái sử dụng `FixtureShutdown` đã có trong repo, gắn vào model chỉ ở navigation/benchmark fixture. Service callback chỉ đặt cờ; update thread emit Stop. Verifier xác minh PID/start time/boot/process group, loaded library SHA và read-only false request trước arm. Khi teardown, yêu cầu cooperative stop, chờ đúng PID qua pidfd rồi mới signal launch owner. Không signal đồng thời cả Gazebo group. Acceptance bắt buộc launch exit0, writer joined, contiguous records, dropped0 và không forced SIGTERM/SIGKILL.

World/geometry/checkpoint không sửa; watchdog300ms, E-stop0.85s, heartbeat250ms, tốc độ và gia tốc giữ nguyên. Source snapshots trước sửa ở `ai/evidence/cooperative_shutdown_validation_20261208/source_before/`.

## Chuỗi zero-only

| Phiên | Final zero | Max lease ms | Server exit s | Launch complete s |
|---|---:|---:|---:|---:|
| zero_01 | 117 | 137.408 | 0.465 | 0.672 |
| zero_02 | 133 | 108.912 | 0.628 | 0.836 |
| zero_03 | 142 | 138.602 | 0.685 | 0.996 |
| zero_04 | 129 | 149.276 | 0.589 | 0.848 |
| zero_05 | 128 | 139.150 | 0.713 | 1.034 |
| zero_06 | 116 | 146.254 | 0.653 | 1.065 |
| zero_07 | 167 | 149.072 | 0.550 | 0.762 |
| zero_08 | 126 | 134.971 | 0.526 | 0.734 |
| zero_09 | 107 | 147.693 | 0.698 | 0.959 |
| zero_10 | 114 | 126.810 | 0.549 | 0.759 |

Tổng 1279 final commands đều zero; pose/yaw không đổi, wheel targets zero. Mỗi run có PID và publisher GID riêng; hashes các source được auditor đối chiếu bằng nhau. Native writer summary đủ, dropped0, một Stop update-thread, Gazebo process exit0 trước signal launch. Tuổi lease lớn nhất 149.276 ms <300ms. Thời gian teardown không phải stop latency từ robot chuyển động; không so nó với tiêu chí E-stop0.85s.

Raw: `ai/evidence/cooperative_shutdown_validation_20261208/zero_01` đến `zero_10`; `zero_series_outcomes.json`, `zero_series_verified.json`, mỗi `independent_audit.json`, `cooperative_shutdown_identity.json`, `cooperative_shutdown_completion.json`, launch logs và native writer summaries. `run_zero_only.sh` và `run_zero_series.py` giữ exact commands/exit codes. Không retry/ghi đè run cũ.

## PPO sau zero-gate

`ppo_01` runtime exit1, watchdog expired ở command age311.737ms, **trước arm**. Supervisor không được cấp quyền; không có nonzero final commands hoặc displacement. Trước expiry, supervisor publish49 hoàn tất rồi không gọi publish50 trong314.861ms. Timer45→46 gap323.198ms; publish50 chỉ0.417ms. Bằng chứng này định vị khoảng trễ trước publish tiếp theo, chưa phân biệt executor/lock/GIL/scheduling. SAC tiếp theo **NOT RUN**. Không gọi historical304.510ms hoặc318.592ms đã được giải quyết.

## Regression

Lần đầu suite: **1 FAIL /429 PASS**: blocked-worker test không hoàn tất `ready.wait(8)` trước arm. Raw failure giữ tại `regression/`. Không đổi timeout/test. Focused rerun nguyên test PASS; full rerun nguyên source **430 PASS**, py_compile, hai ROS packages build và git diff --check exit0. Commands, durations và exact exit codes ở `regression_followup/`, `regression_full_followup/`. Không dùng rerun để xóa failure ban đầu.

## Giới hạn

10/10 PASS chứng minh cleanup và zero-only reliability của batch, không bảo đảm real-time tuyệt đối trên laptop/WSL và không thay cho policy-loaded gate. Historical watchdog/publish/rclpy causes vẫn UNRESOLVED. Chẩn đoán mới lưu ở `ai/evidence/runtime_prearm_stall_20261208/`; không mở rộng motion/benchmark khi gate còn lỗi.


## Git và bảo toàn

Branch `feat/gazebo-policy-adapter`; HEAD `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`; main vẫn `063012aa6fc618045ee6b0875ef1aaf56db14306`. Snapshot cuối: **19 tracked modified,226 untracked entries ở chế độ git status normal,0 staged**. Exact listing: `ai/evidence/runtime_prearm_stall_20261208/git_status_final.txt`; diff stat: `git_diff_stat_final.txt`; tracked patch và source snapshots/SHA manifests được giữ. Core dump untracked có từ trước được bảo toàn, không thêm vào commit. Không commit, push, merge, đổi main hoặc sửa Overleaf/checkpoints.
