# Pilot PPO/SAC có giới hạn — 2026-12-08

Cấu hình đang dùng đã PASS bốn pilot riêng, 1,5 rồi 2,5 giây wall-clock cho mỗi checkpoint PPO/SAC. Đây là kiểm chứng chuyển động và dừng; chưa hoàn thành điều hướng và không tính vào benchmark.

| Run | Kết quả | Dịch chuyển Gazebo tối đa (m) | Dừng Gazebo / odom (s) | Đạt goal |
|---|---|---:|---|---|
| sac15_01 | PASS | 0.010144 | 0.015434 / 0.040159 | Không |
| ppo15_01 | PASS | 0.010424 | 0.027750 / 0.172107 | Không |
| sac25_01 | PASS | 0.019803 | 0.004910 / 0.032298 | Không |
| ppo25_01 | PASS | 0.017786 | 0.032084 / 0.162212 | Không |

Trước đó zero-only trên cùng revision PASS. Trace supervisor/watchdog không mất bản ghi; lệnh sau deadline bằng zero, quyền publisher duy nhất, arm tường minh, clock/epoch/sensor/TF và abort độc lập được audit. Mỗi run có `result.json`, `independent_audit.json`, trajectory CSV, worker/supervisor/watchdog JSONL, checkpoint SHA-256 và log cleanup.

Giới hạn pilot giữ 0,02 m/s và ±0,04 rad/s. Deadline tối đa 2,5 s nằm trong bound 3 s hiện có của supervisor; smoke cũ vẫn 0,8 s policy / 0,5 s synthetic. Ngưỡng watchdog 300 ms, stop 0,85 s và dwell 0,20 s mô phỏng không đổi. Không thay checkpoint, physics, acceleration, QoS hay executor.

Goal ban đầu nằm khoảng 95,8° về bên trái so với hướng robot. Khoảng cách goal tăng nhẹ trong các cửa sổ ngắn khi robot vừa tiến vừa xoay. Không được ghi đây là goal progress hoặc goal completion. Với cap 0,02 m/s, 120 s mô phỏng chỉ cho tối đa 2,4 m, nhỏ hơn khoảng cách cần thiết của scenario này; cần qualification tốc độ phù hợp trước benchmark.

Regression của revision pilot: **469 pytest PASS**, hai ROS package build PASS, py_compile và diff-check PASS. Đây là kết quả của revision pilot trước thay đổi envelope qualification tiếp theo; không dùng thay kết quả kiểm thử revision mới.

Evidence: `ai/evidence/controlled_policy_pilot_20261208/`, gồm các script, lệnh/exit code, regression logs và source-before. Thất bại lịch sử 304,510 ms / 318,592 ms vẫn UNRESOLVED; các PASS mới không thay nhãn lịch sử.
