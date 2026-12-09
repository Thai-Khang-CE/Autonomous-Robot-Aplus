# Stage C-SIM — thứ tự trigger và lệnh dừng

Ngày 2026-12-07, branch feat/gazebo-policy-adapter, HEAD 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158.

## Kết quả

| Hạng mục | Kết quả | Bằng chứng |
|---|---|---|
| Checkpoint dùng cho PPO và SAC | **PASS**. Hai file seed 0 trong thư mục projects Windows có SHA-256 trùng hồ sơ Stage A. Cả hai replay CPU tất định chạy exit 0. | [SHA-256](../evidence/stage_c_checkpoint_recovery_20261207_01/checkpoint_sha256.txt), [PPO](../evidence/stage_c_checkpoint_recovery_20261207_01/ppo.json), [SAC](../evidence/stage_c_checkpoint_recovery_20261207_01/sac.json) |
| Pre-arm zero-only và abort độc lập | **PASS**, exit 0. Cả hai tầng chấp nhận arm ở epoch 0. 220 lệnh cuối zero, lệch pose/yaw bằng 0, watchdog status age tối đa 71,536 ms. Abort service Gazebo trả thành công. | [Kết quả](../evidence/stage_c_requalification_zero_20261207_01/run_output/result.json), [abort](../evidence/stage_c_requalification_zero_20261207_01/run_output/independent_abort_events.jsonl) |
| Moving-stop 0,5 s ở 0,02 m/s | **FAIL**, exit 1. Có một lần supervisor gọi publish khác zero sau trigger và một mẫu wheel target khác zero sau trigger. | [Kết quả](../evidence/stage_c_requalification_moving_stop_20261207_01/run_output/result.json), [supervisor](../evidence/stage_c_requalification_moving_stop_20261207_01/run_output/supervisor.jsonl), [watchdog status](../evidence/stage_c_requalification_moving_stop_20261207_01/run_output/watchdog_status.csv) |
| Bộ lưu artifact khi FAIL | **PASS trong nhánh lỗi thật**. Cả bốn artifact trọng yếu được lưu, gồm 334 mẫu odometry, 211 mẫu lệnh cuối và 677 mẫu trạng thái watchdog. | [Snapshot](../evidence/stage_c_requalification_moving_stop_20261207_01/run_output/exception_stop_observation.json) |
| Policy và Nav2 pilot trên cấu hình này, benchmark 300 × 3 | **NOT RUN**. Gate B1b/C1 **BLOCKED**. | [Checklist](stage_c_checklist.md) |

## Vì sao xung mới có đủ chuyển động

Ở phép thử 0,2 s cũ, khoảng từ watchdog receive gần lần phát lệnh khác zero đầu tiên đến receive cuối trước trigger chỉ còn 31 ms theo simulation time. Ba mẫu wheel target khác zero trước trigger trải trên 14 ms theo simulation time. Khớp thời gian chỉ hỗ trợ ước lượng theo cửa sổ, vì Twist không có ID. Với giới hạn tăng tốc DiffDrive 0,12 m/s², đi từ đứng yên tới ngưỡng odometry 0,005 m/s cần ít nhất khoảng 41,7 ms simulation time trong mô hình limiter. Đây là giải thích phù hợp với dữ liệu thiếu kích thích của lần cũ. CSV odometry của lần cũ vẫn không thể khôi phục. [Gazebo DiffDrive](https://gazebosim.org/api/sim/8/classgz_1_1_1sim_1_1systems_1_1DiffDrive.html), [kết quả cũ](stage_c_runtime_gate_update.md).

Cửa sổ thử mới 0,5 s nằm trong cap sẵn có của runner. Vận tốc mục tiêu vẫn 0,02 m/s và angular bằng 0. Runner kiểm tra lại monotonic deadline sau bước chờ và trước khi gửi candidate. Lần thử mới đo được 0,01422 m/s odometry trước trigger và độ dời Gazebo tối đa 1,253 mm, xác nhận điều kiện tiền stop mà lần cũ thiếu.

## Nguyên nhân trực tiếp của FAIL lần mới

Lấy mốc từ timestamp monotonic của file trigger đã lưu, tương ứng sự kiện stagec-bounded-stop-174697. Mốc file nằm ngay sau timestamp khởi phát trong runner, nên các độ trễ dưới đây là tương đối so với mốc lưu. Toàn bộ bên phát và watchdog được kiểm tra cùng boot ID. Không có suy luận rằng một ROS Twist là cùng một gói với một lệnh Gazebo cụ thể.

| Sự kiện | Sau trigger |
|---|---:|
| Timer supervisor bắt đầu | 0,794 ms |
| Supervisor thực sự gọi publish sequence 192, 0,02 m/s | 7,947 ms |
| Observer nhận một lệnh cuối 0,02 m/s | 9,731 ms |
| Supervisor xử lý callback stop cùng event ID | 11,433 ms |
| Supervisor gọi publish zero | 11,547 ms |
| Watchdog nhận stop có cùng event ID | 499,183 ms |
| Abort độc lập trả thành công | 748,411 ms |

Callback timer chạy trước callback stop và sử dụng candidate còn tươi. Publish sequence 192 được ghi sau mốc trigger và trước khi supervisor nhận biết stop. Vì vậy nguyên nhân trực tiếp là khoảng thời gian giữa trigger từ tiến trình thử và lúc supervisor xử lý stop trong executor. Trace này xác định thứ tự các sự kiện, chưa tách được phần DDS delivery khỏi phần chờ executor. Không ghi nhận publish khác zero sau khi supervisor xử lý stop. Kết quả lịch sử 304,510 ms và 318,592 ms vẫn **UNRESOLVED**.

Replay chỉ phần chuyển động với verifier gốc cho thấy robot đạt mẫu bắt đầu trạng thái dừng sau 27,160 ms theo Gazebo và 80,998 ms theo odometry, với dwell 0,20 s mô phỏng. Quãng trôi tương ứng là 0,168 mm và 0,338 mm. Các số đó đạt ngưỡng vật lý 0,85 s và 40 mm. Lệnh nonzero sau trigger vẫn vi phạm tiêu chí độc lập và kết quả gốc giữ nguyên **FAIL**. [Phân tích từ trace](../evidence/stage_c_requalification_moving_stop_20261207_01/offline_stop_analysis.json), [odometry](../evidence/stage_c_requalification_moving_stop_20261207_01/run_output/odometry_samples.csv).

## Quyết định

Đã gỡ điều kiện thiếu checkpoint và đã có bằng chứng định lượng chuyển động, giảm tốc, dừng. Gate còn thiếu bảo đảm thứ tự giữa stop và quyền publish cuối. Với một trigger gửi từ tiến trình khác, việc chỉ sắp xếp timer hoặc thêm callback priority không thể xử lý sự kiện chưa đến supervisor. Một phép dừng định trước cần deadline thu hồi quyền đã được hai tầng xác nhận trước khi phát lệnh, giữ mốc trigger bên ngoài và đối chiếu trace các lệnh đã phát, còn lệnh dừng khẩn bất chợt cần tiếp tục đo cả thời điểm phát yêu cầu, nhận biết, latch và dừng thực. Chưa triển khai deadline mới, chưa đổi điều kiện chấm, và giữ nguyên 300 ms / 0,85 s. Đã dừng thử chuyển động sau lỗi bắt buộc.
