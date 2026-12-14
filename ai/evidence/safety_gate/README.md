# B26–B30 raw evidence

Bản sao byte của các file trong /home/nvviet05/robot_aplus_ws/safety_gate_evidence. File SHA256SUMS ghi checksum từng file raw. Thư mục nguồn còn giữ cả các lượt khởi động thất bại, không chuyển động và lượt thử đo chưa đủ thời gian; không bị xóa.

- preflight_status: zero-command ownership, bridge status, direct e-stop.
- pause_resume_run4: lượt dùng Ruby CLI; raw JSON có pass=true sai, vì pause_wall_deadline_met=false. Kết luận đúng là FAIL theo ngưỡng 0,85 s, xem pause_resume_timing_report.md.
- pause_resume_status và pause_resume_final: hai lượt cuối trên bridge status, có pose, odometry, command, watchdog, request timestamps.
- angular_*_status: bốn lượt dừng quay từ vận tốc khác zero.
- build-bridge.log và pytest_final_123.log: build và regression.

Mỗi lượt chuyển động dùng ROS_DOMAIN_ID và GZ_PARTITION riêng; xung chỉ vào /cmd_vel_policy. Không có PPO/SAC, training hoặc hardware.
