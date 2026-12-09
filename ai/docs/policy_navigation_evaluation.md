# B45–B47: đánh giá chính sách trong fixture Gazebo

**Quyết định hiện hành2026-12-08:** blocker tích hợp/startup đã được gỡ theo22 kiểm tra có chứng cứ;10/10 zero-only, bounded PPO/SAC/fault, supervisor/bridge SIGSTOP và SIGKILL đều đạt đúng phạm vi. [Trang trạng thái cổng hiện hành và raw evidence](b1b_gate_status.md). Full goal navigation/Stage C chưa hoàn tất; các trạng thái và failures dưới đây là lịch sử, không relabel.


## Kiểm tra trước lượt SAC

Tại đầu lượt này nhánh `feat/gazebo-policy-adapter` ở commit `e08c15715514c1af6f89e752ba25a7d78a96081a`, working tree sạch. Mã và [bằng chứng B38–B44](../evidence/stop_latency/) xác nhận event ID xuyên đường ROS/Gazebo, stop theo pose 0,023823 s và odometry 0,050869 s cho PPO 0,8 s. Hằng số `STOP_TIME=0.85` trong `qualify_gazebo_stop.py` không đổi. Ngưỡng vận tốc dừng là 0,003 m/s, 0,005 rad/s trong cửa sổ 0,20 s simulation time. Checkpoint SAC được chỉ định với SHA-256 `9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54`; harness xác minh hash trước khi dựng ROS/Gazebo.

## Kết quả SAC 0,8 s

**FAIL ở cổng pre-arm, chuyển động NOT RUN.** Lượt có ROS domain hợp lệ dùng fixture cô lập, `/cmd_vel_policy`, supervisor duy nhất trên `/cmd_vel`, Gazebo watchdog duy nhất trên lệnh DiffDrive và preflight fingerprint đã duyệt. Harness kiểm tra LaserScan 360 tia hữu hạn, odometry và topic ownership trước khi chờ policy candidate. Trong 8 s pre-arm, không có candidate khác zero đủ mới. Log worker ghi `invalid_clock` rồi `clock_rewound`; `RosPolicyInputs` và adapter chốt fail-safe khi đồng hồ lùi, nên lệnh policy duy trì zero. Không có ROS/Gazebo arm cho chuyển động.

[Watchdog gốc](../evidence/controlled_policy_navigation/sac_080/watchdog.log) và [pose CSV trích từ chính log đó](../evidence/controlled_policy_navigation/sac_080/gazebo_pose.csv) có 105 mẫu `awaiting_command`, 800 `zero_only`, 1071 `expired`; `max |x|=|y|=|yaw|=0`. `expired` ở đây là hết hạn lệnh zero, không phải bằng chứng dừng từ chuyển động. Không có event dừng có ID, quỹ đạo tiến, stop latency hoặc goal outcome để chấm PASS. [Failure summary](../evidence/controlled_policy_navigation/sac_080/failure_summary.json) ghi rõ các trường NOT RUN.

Lần gọi đầu dùng ROS domain 241 không hợp lệ với giới hạn cổng DDS và thư mục `tee` chưa tồn tại; nó không khởi động được trial. [Bản ghi lỗi cấu hình](../evidence/controlled_policy_navigation/setup_attempt.txt) là chép lại từ console, không phải raw log. Lượt kế tiếp dùng domain 180 mới là thử SAC được phân tích ở trên. Chưa có raw `/clock` để khẳng định nguyên nhân phát sinh rewind; việc worker được khởi chạy trước Gazebo là một giả thuyết cần kiểm chứng, không phải kết luận.

Tiêu chí thành công navigation được định nghĩa trong `ai/configs/environment.yaml`: khoảng cách tâm robot đến goal ≤0,25 m. Lượt SAC này không có chuyển động nên **không có thành công navigation**. PPO 0,8 s trước đó chỉ giảm khoảng cách từ 0,8 m xuống khoảng 0,795 m; cũng chưa đạt mục tiêu.
