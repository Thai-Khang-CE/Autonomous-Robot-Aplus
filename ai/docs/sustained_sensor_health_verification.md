# Tính ổn định cảm biến dài hạn và ứng viên physics 2 ms

Ngày 2026-12-08, các historical FAIL giữ nguyên. Profile 1 ms / LiDAR 20 Hz có khoảng trống scan thực trong SAC full validation. Không tăng ngưỡng stale, không bypass supervisor, không kết luận lỗi ở DDS chỉ từ reception timestamps.

## No-motion comparison

Sau sửa race timestamp của observer, hai phiên riêng chỉ dùng zero, mỗi phiên hơn 120 s wall khi armed:

| Profile | RTF trung vị khi armed | P05 RTF | Max gap scan ROS (ms) | Native LiDAR max gap (ms) | Kết quả |
|---|---:|---:|---:|---:|---|
| 1 ms / 20 Hz | 0,395 | 0,105 | 291,955 | 291,722 | PASS một phiên |
| 2 ms / 20 Hz | 0,866 | 0,224 | 205,487 | 218,106 | PASS một phiên |

Không coi hai lần chạy riêng là benchmark hiệu năng được randomized. Collector 0 dropped; CPU dùng khoảng 5% của một core, có thể ảnh hưởng timing. Không có paired tracing-off control cho long fixture này nên chưa định lượng tuyệt đối overhead. Stats và resource logs là read-only, không command publisher.

Ứng viên chỉ thay `<physics><max_step_size>` 0,001 → 0,002 s trong một bản world validation mới. Script canonical XML xác minh revert riêng timestep thì world giống hệt. World cũ, start/goal, maps, seed và manifest benchmark không đổi. Cấu hình này chưa áp cho held-out. RTF tăng là headroom đo được; không chứng minh đã tìm cơ chế rendering hoặc OS scheduling cụ thể, không giải thích các thất bại watchdog lịch sử.

## Moving-stop qualification trên ứng viên

Zero-only strict và sáu pulse synthetic 1,5 s wall đều PASS, gồm arc 0,05/0,10 rồi 0,07/±0,15, đi thẳng 0,07 và spin ±0,15. Odometry đạt ≥90% target từng trục có yêu cầu; Gazebo pose chứng minh chuyển động, dừng, không tái kích hoạt. Giữ stop 0,85 s, residual travel 0,04 m, rotation 0,03 rad, dwell 0,20 s mô phỏng, watchdog 300 ms và guard heartbeat 250 ms.

Max stopping quan sát: Gazebo 0.014434 s, odometry 0.164839 s.
Không suy ra policy navigation hoặc contact parity đã hoàn thành từ các pulse. Các pilot policy và Nav2 trên profile mới vẫn cần kiểm chứng riêng.

## Evidence

- `ai/evidence/sustained_sensor_health_20261208/profile_comparison.json`: chỉ tính thống kê trong armed window.
- `snapshot_fixed_1ms20hz/`, `candidate_2ms20hz/`: ROS CSV, watchdog/supervisor trace và cleanup receipts.
- `*.health.jsonl`, `*.health.summary.json`: WorldStatistics, native scan và resource/proc counters, CLOCK_MONOTONIC cùng boot; simulation time tách riêng.
- `physics2ms_candidate_change.json`, `physics2ms_candidate_manifest.yaml`: canonical delta và candidate world hash.
- `ai/evidence/candidate_physics_motion_20261208/qualification_summary.json`: sáu stopping results, actual peak velocities, audit cùng revision.
- `regression/`: pytest, hai ROS builds, compile và diff-check hiện hành.
