# Phân tích vòng đời watchdog Gazebo sau reset

## Tái hiện độc lập trong phiên Gazebo mới

Hai fixture cô lập mới dùng ROS_DOMAIN_ID và GZ_PARTITION riêng, một publisher Gazebo /world/aplus/clock và một bridge GZ_TO_ROS cho /clock. Không có owner /cmd_vel trong các trace chẩn đoán. PID/start-ticks Gazebo không đổi xuyên suốt từng trace. C++ plugin ghi configure/reset/destroy với PID, entity và monotonic wall time.

| Reset | PID Gazebo | Plugin cũ | Topology sau reset |
|---|---:|---|---|
| all | 14726 | configure entity 26 tại 7829.65 s; reset tại 7833.35 s; destroy tại 7833.36 s | world clock 1; watchdog, guarded_cmd_vel, odom Gazebo đều 0 publisher |
| time_only | 14460 | configure entity 26 tại 7754.84 s; reset tại 7758.52 s; destroy tại 7758.53 s | cùng mẫu publisher 1/0 |

Reset time_only với model-list trước/sau cho thấy robot_aplus có trước reset và **không còn** sau reset; các tường và floor vẫn có. Robot được tạo động qua ros_gz_sim create, nên reset của fixture này loại entity đó và hủy system plugin gắn với nó. World clock tiếp tục phát trong cùng PID, do đó publisher mất không phải do Gazebo process chết hay Windows tắt. Không coi ROS bridge /scan hoặc /odom còn endpoint publisher là bằng chứng sensor Gazebo còn hoạt động: endpoint bridge có thể tồn tại sau khi nguồn Gazebo mất.

## Sửa quy trình reset

simulation.launch.py có tùy chọn spawn_robot, mặc định true để giữ luồng launch hiện có. Fixture phục hồi dùng spawn_robot:=false, dựng world/clock/bridge và supervisor trước. Script verify_clock_rearm.py chỉ phát candidate TwistStamped zero, xác nhận không có model/watchdog cũ, rồi gọi ros_gz_sim create để spawn robot. Sau reset, script đòi model cũ biến mất, watchdog/odom cũ không còn publisher, sau đó spawn một robot mới. Chỉ khi plugin mới phát watchdog zero_only, scan/odom/TF mới và một clock source hợp lệ thì nó gọi service arm tường minh. Không xóa chốt plugin cũ, không giả lập downstream status và không thay đổi lease hoặc ngưỡng dừng 0,85 s.

Log vòng đời trong rearm_all: cùng Gazebo PID 15438, entity 26 configure → reset → destroy; entity 55 configure sau respawn. rearm_time cũng có cùng chuỗi với PID 15813. Chốt downstream vẫn độc lập với supervisor/policy; không có quyền arm tự động sau reset.
