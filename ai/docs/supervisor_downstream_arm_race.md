# B1b: khắc phục race giữa arm supervisor và watchdog downstream

**Ngày:** 2026-12-07
**Branch / HEAD:** feat/gazebo-policy-adapter / 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158
**Quyết định:** Nguyên nhân của lần SAC pre-arm failure đã được xác định và có sửa ở supervisor; xác minh tích hợp cho sửa đổi mới **BLOCKED**, vì phép kiểm tra dịch vụ E-stop dừng trước khi arm. Không chạy lại policy hay chuyển động.

## Nguyên nhân đã xác nhận

Trong evidence stage_c_sac_policy_smoke_20261207_01, trình tự arm cho phép supervisor chuyển candidate trước khi watchdog downstream xác nhận trạng thái leased:

| Sự kiện | CLOCK_MONOTONIC | Bằng chứng |
|---|---:|---|
| Supervisor chấp nhận arm trong khi downstream còn zero_only | 168357.669998 s | supervisor.jsonl, arm_transition accepted=true |
| Gọi service arm của Gazebo | 168357.686625 s | gazebo_service_calls.jsonl |
| Supervisor quyết định phát candidate khác zero khi downstream vẫn zero_only | 168357.857355 s | supervisor.jsonl, output_linear=0.00593748, output_angular=0.02968742 |
| ROS observer ghi nhận lệnh cuối khác zero | 168357.857896 s | final_commands.csv |
| Watchdog nhận lệnh trong cùng khoảng thời gian | 168357.857872 s | watchdog.jsonl, cùng WSL boot ID |
| Supervisor quan sát downstream chuyển sang invalid_command | 168357.861521 s | supervisor.jsonl |
| Service arm downstream trả thất bại | 168358.081239 s | gazebo_service_calls.jsonl, response rỗng, success=false |

Hai mốc observer/receiver cách nhau khoảng 24 µs, cùng CLOCK_MONOTONIC và boot ID. Twist không có ID duy nhất, nên đây là tương quan theo thời gian, không phải ghép chính xác từng message. Kết luận nhân quả được củng cố bởi trạng thái chuyển ngay sau đó và nhánh C++ OnCommand(): watchdog ở trạng thái chưa arm sẽ latch invalid_command khi nhận lệnh khác zero; OnArm() chỉ chấp nhận zero command, không latch và lease còn mới. Vì vậy service arm bị từ chối. Đây là nguyên nhân của lần SAC pre-arm failure nói trên; không chứng minh hay giải thích hồi tố các lỗi watchdog lịch sử.

## Sửa đổi fail-closed

Trong ai/src/robot_aplus_rl/ros_command_supervisor.py:

- Supervisor arm chỉ khởi tạo trạng thái chờ downstream acknowledgement.
- Trong lúc chờ, mọi policy candidate bị bỏ; timer supervisor tiếp tục gửi zero.
- Chỉ mở candidate mới sau status downstream mới hơn arm request, có leased, wheel_targets_zero=true, status cùng boot, PID và epoch downstream, nguồn thời gian fresh trong epoch supervisor, và process start identity vẫn khớp.
- Candidate đến trước acknowledgement không được lưu để dùng lại.
- Status sai/malformed, đổi PID/epoch, stale status hoặc wheel state không an toàn làm supervisor disarm và phát zero.
- Gate trước arm cũng yêu cầu status zero_only, wheel zero, process đang tồn tại và status có boot/epoch/PID/source timestamp hợp lệ.

Không sửa command message, QoS, watchdog timeout 300 ms, stop threshold 0.85 s, velocity/acceleration limits hay logic watchdog. Không có auto-arm.

Regression mới trong ai/tests/test_ros_command_routes.py bao phủ candidate bị chặn trước lease acknowledgement, mở gate sau status leased zero mới, wheel target khác zero, epoch đổi, boot/PID/status metadata sai hoặc process không tồn tại.

## Kiểm chứng

| Kiểm tra | Kết quả | Bằng chứng |
|---|---|---|
| Tập trung supervisor/route tests | **PASS, exit 0** | ../evidence/arm_race_remediation_20261207_01/pytest_focused_final.log |
| Toàn bộ pytest | **PASS, 350 tests, exit 0** | ../evidence/arm_race_remediation_20261207_01/pytest_full_final.log |
| ROS build | **PASS, 2 packages, exit 0** | ../evidence/arm_race_remediation_20261207_01/colcon_build_final.log |
| compileall | **PASS, exit 0** | ../evidence/arm_race_remediation_20261207_01/verification_summary.json |
| py_compile hai file đã sửa | **PASS, exit 0** | ../evidence/arm_race_remediation_20261207_01/verification_summary.json |
| git diff --check | **PASS, exit 0** | ../evidence/arm_race_remediation_20261207_01/verification_summary.json |

Môi trường: Ubuntu 24.04 WSL2, ROS 2 Jazzy, Gazebo Harmonic 8.15.0, Python 3.12.3, rmw_fastrtps_cpp, boot ID ea28c212-0d30-44cc-b9fd-3ed571f00fdf.

### Tích hợp zero-only sau sửa

Một lần chạy verifier mới zero_only_prearm dừng **trước arm** tại RuntimeError("downstream abort service is missing or already latched"). Watchdog status vẫn là zero_only, wheel_targets_zero=true; có 1 ROS clock publisher, 101 scan, 242 odom, 336 TF và 279 watchdog-status samples. Có 84 watchdog receives và 84 lease refreshes. 11 lệnh cuối đã ghi đều zero; không có hàng nào wheel target khác zero; ground-truth pose đứng nguyên và độ trôi odometry tối đa là 1.53e-15 m. Không supervisor arm, downstream arm hay policy motion xảy ra.

Run này xác nhận khởi động và zero-only command flow, nhưng **không đi qua phép kiểm tra E-stop service và không kiểm thử được handshake arm mới**. Verifier hiện không lưu riêng cặp transport_ok/response của probe; vì thế chưa phân biệt được service discovery/transport timeout với phản hồi đã latch. Không được coi lỗi này là đã sửa hoặc đoán nguyên nhân.

Raw evidence, không ghi đè lần thất bại:

- Lần SAC thất bại do arm race: ../evidence/stage_c_sac_policy_smoke_20261207_01/
- Lần zero-only dừng trước arm: ../evidence/arm_race_remediation_20261207_01/zero_only_prearm/
- Tổng hợp kiểm chứng và Git snapshot: ../evidence/arm_race_remediation_20261207_01/verification_summary.json

## Quyết định gate

- **PASS:** Root cause cụ thể của SAC arm race được tái dựng; sửa đổi supervisor và offline regression.
- **FAIL:** Tích hợp zero-only mới dừng ở probe dịch vụ E-stop; không đủ bằng chứng để xác nhận arm handshake mới chạy trên supervisor/watchdog thật.
- **BLOCKED:** B1b motion gate vẫn đóng. Không chạy SAC/PPO motion, navigation, benchmark hoặc Stage C motion.
- **NOT RUN:** SAC retry sau sửa, PPO, goal completion, mở rộng thời lượng và benchmark.

Các mốc watchdog 304.510 ms, publish 318.592 ms và rclpy RuntimeError lịch sử vẫn **UNRESOLVED**. Không có commit, push, merge hay thay đổi main. Ngưỡng 300 ms và 0.85 s được giữ nguyên.

## Cập nhật 2026-12-08 — native E-stop probe và candidate boundary

Native read-only readiness probe đã qua fixture có subscription và tích hợp Gazebo zero-only; explicit arm/lease acknowledgement đã quan sát. Candidate tạo trước ack nhưng đến sau ack được tái hiện bằng regression FAIL và đã sửa; 370 tests PASS. Ba phiên zero-only khác mục tiêu PASS, không có chuyển động. Lỗi timing lịch sử vẫn UNRESOLVED, B1b motion acceptance chưa hoàn tất. Chi tiết và raw evidence: [estop_probe_recovery.md](estop_probe_recovery.md).
