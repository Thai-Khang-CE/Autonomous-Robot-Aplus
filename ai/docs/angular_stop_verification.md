# B29: dừng chuyển động góc trong Gazebo

Bốn lượt quay tại chỗ trong motion_safety_fixture.sdf dùng xung **+0,05 rad/s**, vận tốc tịnh tiến zero. Candidate chỉ vào /cmd_vel_policy; supervisor độc quyền ROS /cmd_vel; bridge độc quyền Gazebo /model/robot_aplus/cmd_vel; watchdog độc quyền guarded topic của DiffDrive. [Preflight](../evidence/safety_gate/preflight_status.log) xác nhận một publisher từng route, e-stop trực tiếp, wheel targets zero và fingerprint binary, fixture, Xacro, bridge. Watchdog chỉ cho quay trong fixture: |ω| ≤ **0,08 rad/s**, |yaw| ≤ **0,12 rad**, arm tối đa **2 s**, lease **300 ms**. Abort ngoài hẹn sau **4 s**, launch và probe có timeout ngoài.

Ngưỡng **đặt trước chuyển động góc**: odometry và vận tốc suy ra từ yaw pose Gazebo ≥ **0,02 rad/s** ngay trước fault; xuống ≤ **0,005 rad/s** và giữ **0,20 s simulation time**; fault tới đầu đoạn ổn định ≤ **0,85 s wall** ở cả hai nguồn; quay dư sau fault ≤ **0,03 rad** ở cả hai. Wheel targets zero, không lệnh tịnh tiến khác zero. Yaw Gazebo từ pose ECS, yaw odometry từ quaternion; angular.z odometry lấy trực tiếp từ DiffDrive.

| Fault / raw log | ω trước fault odom / Gazebo (rad/s) | Dừng Gazebo / odom (s wall) | Quay dư Gazebo / odom (rad) | Watchdog | Kết quả |
|---|---:|---:|---:|---|---|
| [Candidate timeout](../evidence/safety_gate/angular_candidate_timeout_status.log) | 0,0500 / 0,0537 | 0,281 / 0,324 | 0,005263 / 0,004950 | leased, supervisor stale_command | **PASS** |
| [SIGKILL supervisor](../evidence/safety_gate/angular_supervisor_loss_status.log) | 0,0500 / 0,0538 | 0,292 / 0,341 | 0,007356 / 0,007550 | expired | **PASS** |
| [SIGKILL bridge](../evidence/safety_gate/angular_bridge_loss_status.log) | 0,0500 / 0,0538 | 0,282 / 0,327 | 0,010256 / 0,009550 | expired; bridge chỉ đọc odom còn chạy | **PASS** |
| [E-stop Gazebo](../evidence/safety_gate/angular_emergency_stop_status.log) | 0,0500 / 0,0538 | 0,021 / 0,051 | 0,000053 / 0,000850 | emergency_stop | **PASS** |

Cực đại quan sát: **0,341 s**, **0,010256 rad**. Vận tốc odometry cuối cả bốn bằng **0 rad/s**. Mỗi thư mục evidence có raw [pose](../evidence/safety_gate/angular_bridge_loss_status/gazebo_pose.csv), [odometry](../evidence/safety_gate/angular_bridge_loss_status/odometry.csv), command, watchdog và supervisor logs. Lượt supervisor trước sửa cửa sổ đo thiếu 0,20 s; lượt sau bị lease từ chối trước arm, không chuyển động. Chúng nằm ngoài repo tại safety_gate_evidence và không được tính PASS.

Lệnh từng lượt: timeout -k 12s 65s python ai/scripts/qualify_gazebo_stop.py --phase angular_PHASE --output DIR --preflight approved_fixture.json; source ROS Jazzy/overlay và dùng domain/partition riêng. Cả bốn lượt cuối exit 0. Build overlay bằng colcon cho robot_aplus_description và robot_aplus_simulation exit 0.

**NOT RUN:** quay âm, tốc độ góc khác, tiến và quay cùng lúc, pause khi quay, PPO/SAC, điều hướng vòng kín, phần cứng. Kết quả không là bảo đảm phanh ngoài fixture.
