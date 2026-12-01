# B1a — Xác minh đường lệnh ROS và Gazebo

## Cấu hình kiểm tra

Ubuntu 24.04 WSL2, ROS 2 Jazzy, Gazebo Harmonic 8.15.0. Chạy headless bằng renderer mặc định trên `baseline.sdf`, mỗi ca có ROS domain riêng (137–140), discovery DDS ở `LOCALHOST`, không dùng static peers, và Gazebo partition riêng. Mỗi launch được giới hạn 40 giây, probe 65 giây. Giữ Xacro ở `allow_motion=false`. Không chạy policy trong các ca ROS. Probe gửi đúng hai dạng candidate có Twist zero để kiểm tra đường phản hồi: frame sai và timestamp đã cũ 1 giây.

## Ownership quan sát được

| Đường lệnh | Thành phần phát/nhận đã kiểm tra |
|---|---|
| ROS `/cmd_vel_policy` | Một publisher `zero_command_probe`, kiểu TwistStamped. Supervisor đăng ký subscriber. |
| ROS `/cmd_vel` | Một publisher `command_safety_supervisor`, kiểu Twist. Trước khi supervisor khởi động, graph không có publisher tại topic này. |
| Gazebo `/model/robot_aplus/cmd_vel` | Một publisher kiểu `gz.msgs.Twist` từ bridge theo cấu hình ROS_TO_GZ. Watchdog nhận ở đây. Một observer ghi log. |
| Gazebo `/model/robot_aplus/guarded_cmd_vel` | Một publisher kiểu `gz.msgs.Twist` phía simulator, đi vào DiffDrive. Bridge giữ nguyên ở topic đầu vào. |

Probe dùng `node.get_publishers_info_by_topic` và `gz topic -i -t`, xác nhận từng đường trước mỗi fault. Echo Gazebo có các message `linear {}` và `angular {}`. Tất cả Twist ROS được lấy mẫu có đủ sáu thành phần bằng 0. Đây là kiểm tra topology trong partition cô lập. Chưa cấu hình ACL chống publisher bên ngoài.

Các candidate frame sai hoặc cũ không tạo lệnh chuyển động trong probe. Do cả hai đều mang zero và phiên baseline không cung cấp goal hợp lệ, kết quả live này chưa cô lập chính xác nhánh từ chối hoặc xác minh chặn NaN/Inf trên dây. Các ca này đã PASS trong kiểm thử Python B0 chạy lại. Scan baseline có 360 tia, 0 hữu hạn và 360 `+Inf` trong cả bốn ca. Adapter hiện mặc định từ chối `+Inf`. Không tự bật quy ước no-return trong B1a.

## Tái chạy

Từ workspace build Stage B1a riêng, source ROS và install overlay. Giữ zero-only trong Xacro và dùng domain/partition chưa dùng.

```bash
source /opt/ros/jazzy/setup.bash
source "$HOME/robot_aplus_ws/stage_b1_evidence/install/setup.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
export ROS_DOMAIN_ID=137 GZ_PARTITION=robot_aplus_b1a_probe
export PYTHONPATH="$PWD/ai/src:${PYTHONPATH:-}"
timeout -k 12s 65s python ai/scripts/verify_gazebo_command_path.py \
  --phase supervisor_loss --output /tmp/robot-aplus-b1a-probe
```

Bằng chứng nằm trong `~/robot_aplus_ws/stage_b1_evidence/`, gồm stdout theo từng phase, launch logs, watchdog telemetry và Gazebo command echo. [Kết quả mất lệnh và phanh](downstream_stop_verification.md)
