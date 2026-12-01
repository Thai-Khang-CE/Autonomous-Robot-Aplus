# B53–B55: sửa và kiểm chứng phục hồi đồng hồ

## Thay đổi

- verify_policy_navigation.py chờ đúng một nguồn ROS/Gazebo clock cùng scan/odom mới trước khi chạy worker; từ chối clock cũ trước launch. Điều kiện chờ DDS tối đa 30 s vì preflight đầu FAIL do kiểm tra endpoint quá sớm. Log FAIL được giữ.
- RosPolicyInputs theo dõi trực tiếp /world/aplus/clock bằng Gazebo Transport trong worker và supervisor. Clock ROS/Gazebo lùi hoặc invalid mở epoch mới: xóa scan, odom, goal, TF; recovery cần ba tick ROS tăng. Thiếu/stale world clock hay số publisher khác 1 chặn arm. Trạng thái reset downstream cũng mở epoch nếu đến được ROS.
- Worker xóa lịch sử hành động và clock của adapter khi epoch đổi, phát candidate zero. Supervisor disarm khi epoch đổi hoặc nhiều nguồn clock. Lần arm tiếp phải tường minh, có watchdog downstream an toàn và cảm biến mới sau arm. Monotonic clock vẫn dùng cho expiry; stamp mô phỏng chỉ so với stamp mô phỏng.
- Gazebo subscription được unsubscribe khi đóng. Không thay đổi đường policy → supervisor → /cmd_vel, watchdog độc lập hoặc ngưỡng dừng 0,85 s.

| Kiểm tra | Kết quả | Bằng chứng |
|---|---|---|
| Unit startup, reset, invalid, duplicate, pause, recovery | PASS | pytest_full_correct_env.log: 145/145 PASS |
| Một nguồn clock không chuyển động | PASS | single_source2: một publisher, không clock lùi |
| Hai nguồn rồi về một | PASS cho phát hiện lỗi | duplicate_monitored: hai ROS/GZ publisher, 239 bước lùi; cuối trace count 1; không /cmd_vel owner |
| Reset thế giới không chuyển động | PASS cho phát hiện epoch | reset_clean: Gazebo clock 1.501 về 0, epoch 0 sang 1, không /cmd_vel owner |
| Preflight ROS/Gazebo supervisor chỉ phát zero | PASS lần chạy lại | preflight_retry: chỉ supervisor sở hữu /cmd_vel, mọi lệnh nhận được bằng 0, stop event downstream nhận được, 360 beam hữu hạn |
| Preflight kiểm tra nguồn quá sớm | FAIL lịch sử, đã sửa và chạy lại PASS | diagnostic_failures/preflight_final_run.log |
| Build ROS | PASS | colcon_build.log: robot_aplus_description, robot_aplus_simulation |
| SAC motion/re-arm sau reset trong supervisor thật | NOT RUN | B51–B56 cấm chuyển động; chưa gọi arm sau reset trong fixture live |

Lệnh thực tế: PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=ai/src:$PYTHONPATH /home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/bin/python -m pytest -q ai/tests; colcon --log-base /home/nvviet05/robot_aplus_ws/clock_recovery_evidence/colcon_log build --base-paths src --packages-select robot_aplus_description robot_aplus_simulation --build-base /home/nvviet05/robot_aplus_ws/clock_recovery_evidence/build --install-base /home/nvviet05/robot_aplus_ws/clock_recovery_evidence/install; python3 ai/scripts/trace_clock_prearm.py --output PATH --duplicate; python3 ai/scripts/trace_clock_prearm.py --output PATH --reset; python3 ai/scripts/verify_policy_navigation.py --phase preflight --output PATH. Các lệnh ROS/Gazebo dùng ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST, ROS_DOMAIN_ID riêng, GZ_PARTITION=robot_aplus_qualification_* và source ROS Jazzy/install gói.

SHA256SUMS bảo vệ raw CSV/JSON/log. Lần pytest dùng Python hệ thống ghép site-packages khác môi trường FAIL do NumPy/matplotlib và dependency; log giữ riêng, không dùng làm kết quả hồi quy cuối.
