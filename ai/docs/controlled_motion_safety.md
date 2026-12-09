# B75–B80: bằng chứng dừng chuyển động và trạng thái fail closed

Bài `arc_emergency_stop` dùng world `motion_safety_fixture`, external abort process độc lập với policy/supervisor, downstream Gazebo e-stop và timeout bên ngoài. Trước chuyển động: supervisor là owner duy nhất của `/cmd_vel`; fixture là publisher duy nhất của `/cmd_vel_policy`; mỗi topic Gazebo `/model/robot_aplus/cmd_vel` và `guarded_cmd_vel` có một publisher; watchdog đã `zero_only`; arm thành công với clock 1, inputs/TF mới, epoch 0. Không thay vận tốc, gia tốc, watchdog hay giới hạn dừng.

| Đại lượng | Quan sát | Giới hạn |
|---|---:|---:|
| Odom trước trigger | 0,0200 m/s; 0,0400 rad/s | Trong envelope đã kiểm |
| Gazebo trước trigger | 0,0200 m/s; ~0,0430 rad/s đo từ pose | Có chuyển động thật |
| Trigger → pose Gazebo xác nhận dừng | 0,004883 s wall monotonic | ≤0,85 s |
| Trigger → odometry xác nhận dừng | 0,020424 s wall monotonic | ≤0,85 s |
| Dịch chuyển sau trigger | 0,000344 m Gazebo; 0,000420 m odom | ≤0,04 m |
| Góc quay sau trigger | 0,000755 rad Gazebo; 0,000840 rad odom | ≤0,03 rad |

Phép xác nhận dừng yêu cầu velocity odom ≤0,003 m/s và ≤0,005 rad/s, pose Gazebo ổn định ít nhất 0,20 s simulation time và ít nhất bốn mẫu. Có `gazebo_pose.csv`, `odometry.csv`, `supervisor_commands.csv`, `fault_request.json`, `gazebo_arm_request.json`, watchdog/launch/supervisor logs ở `../evidence/sac_motion_qualification/arc_stop/`. Chỉ một bài chuyển động ngắn được thực hiện trong lượt này.

Ở `policy_preflight_updated` FAIL, watchdog vẫn giữ `wheel_targets_zero=true`, không arm, sau supervisor crash chốt `expired` ở command age 300,678 ms. Pose không đổi trong 65 mẫu status. Đây là fail closed quan sát được cho phiên không chuyển động; nó **không** chứng minh SAC dừng từ vận tốc khác zero. Correlated stop của preflight đầu PASS; preflight cập nhật thất bại trước bước đó. Không có chứng cứ SAC gửi lệnh hợp lệ, di chuyển hay dừng, nên đều **NOT RUN**.

Ngưỡng 0,85 s được áp dụng nguyên cho bài arc. Watchdog 300 ms vẫn giữ nguyên. Không có re-arm bất ngờ trong bài arc (supervisor log có một lần arm); preflight FAIL có 0 lần arm. Không có publisher trùng trong hai preflight PASS; lần FAIL thiếu snapshot endpoint tại điểm assert và cần điều tra riêng. Bằng chứng lỗi được bảo toàn nguyên.


## Addendum — motion envelope with persistent Gazebo arm client (2026-12-08)

Positive and negative combined arcs were reverified at 0.02 m/s and ±0.04 rad/s with 0.5 s command windows and the independent abort path. Gazebo/odometry stop latencies were 15.461/33.364 ms (positive) and 20.189/21.631 ms (negative), all below the unchanged 0.85 s criterion. The one bounded SAC policy smoke also stopped in 8.823/145.215 ms (Gazebo/odometry) and had no nonzero final commands after stop. The latest SAC pose moved only 0.733 mm; it did not reach the goal. Details and traces: [bounded requalification](b1b_bounded_policy_motion_qualification_2026-12-08.md).


## Addendum — phân biệt target propagation với thời gian dừng (2026-12-08)

Lượt PPO 0,8 s có một mẫu Gazebo target cũ sau deadline nhưng trước khi supervisor nhận và xử lý stop. Zero command được publish ở +5,079 ms; target latch zero ở +23,423 ms. Điều kiện dừng Gazebo và odometry theo verifier hiện hữu đều PASS trong 0,85 s, với dwell 0,20 s simulation time; không nonzero final /cmd_vel sau terminal và không tái kích hoạt target. Run tích hợp gốc vẫn **FAIL** vì assertion immediate-zero trong harness; re-analysis offline **PASS** không relabel run đó. Harness đã được chỉnh nhưng chưa re-run chuyển động. Cổng PPO tích hợp vẫn **BLOCKED/NOT REVERIFIED**. [Báo cáo và raw trace](b1b_ppo_bounded_stop_harness_correction_2026-12-08.md).
