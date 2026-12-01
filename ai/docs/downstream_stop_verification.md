# B1a — Xác minh dừng ở tầng Gazebo

## DiffDrive và cơ chế triển khai

Đã kiểm tra mã nguồn đúng tag `gz-sim8_8.15.0`. Callback `OnCmdVel` giữ `targetVel`. `UpdateVelocity` tiếp tục dùng target đã lưu và áp limiter mỗi update. Không thấy kiểm tra tuổi command trong đường xử lý đó. Callback disable có thể xóa target khi nhận message, nên bản thân nó vẫn cần một cơ chế phát hiện mất lệnh. [Mã nguồn DiffDrive 8.15.0](https://github.com/gazebosim/gz-sim/blob/gz-sim8_8.15.0/src/systems/diff_drive/DiffDrive.cc)

Đã thêm Gazebo system `CommandWatchdog` chạy trong tiến trình simulator. Nó nhận Twist trên topic public của bridge, chuyển qua topic riêng của DiffDrive và giữ lease **300 ms** theo đồng hồ steady. Hết hạn, pause sau khi đã nhận command, sim update bị treo, reset, lệnh không hợp lệ hoặc emergency stop thì latch. Không có dịch vụ re-arm. Nó ghi zero trực tiếp vào hai component `JointVelocityCmd` tại PreUpdate với priority 10, sau DiffDrive priority 0, đồng thời gửi Twist zero tới DiffDrive để xóa target lưu. E-stop Transport dùng `/model/robot_aplus/command_watchdog/estop` và không phụ thuộc vào ROS bridge. Xacro khóa `allow_motion=false` cho B1a.

## Bằng chứng thực tế zero-only

| Fault | Watchdog và wheel targets | Pose Gazebo trước/sau | Odom |
|---|---|---:|---|
| SIGKILL supervisor | `expired`, hai target zero | ΔXY 0,000000 m | ΔXY < 10⁻¹⁸ m |
| SIGKILL bridge | `expired`, hai target zero | ΔXY 0,000000 m | Không có odom mới sau bridge loss |
| Pause rồi resume | `paused` latched, target zero; odom tiếp tục sau resume | ΔXY 0,000000 m | ΔXY < 10⁻¹⁸ m |
| ROS emergency stop và Gazebo Transport e-stop | Hai dịch vụ phản hồi, watchdog latched `emergency_stop`, target zero | ΔXY 0,000000 m | ΔXY < 10⁻¹⁸ m |

Pose được đọc độc lập bằng `gz model -m robot_aplus --pose`, có độ phân giải in 10⁻⁶ m. Mỗi probe xác nhận các component tại simulator và đọc pose/odom. Các lượt này giữ robot ở trạng thái nghỉ. Thời gian tổng của phép đo bao gồm gọi CLI và nhận odom, không phải latency phanh.

Ca bridge loss đầu tiên bị watchdog latch `simulator_stalled` trong lúc renderer khởi động, trước khi tiêm fault. Sau khi probe đợi scan/odom ổn định rồi mới đưa zero, ca riêng bridge loss PASS với `expired`. Lỗi ban đầu lưu ở `bridge_loss_initial.log`.

## Cổng bắt buộc

**CHƯA ĐẠT.** B1a đã chứng minh mất supervisor/bridge dẫn đến zero setpoint ngay cả khi ROS mất kết nối. Mọi ca bắt đầu với target zero, nên chưa chứng minh dừng từ một setpoint chuyển động, độ giảm tốc hoặc quãng đường dừng. Kiểm tra động lực học, dấu mapping khi bánh chuyển động, giới hạn vận tốc và gia tốc ở đầu ra khác zero đều **NOT RUN**. Các con số 0,25 m/s, 0,7 rad/s, 0,12 m/s² và 0,6 rad/s² có trong Xacro và đã đối chiếu trong unit test, chưa đo trên một quỹ đạo Gazebo.

Giữ khóa zero-only. Việc xác minh guard từ trạng thái khác zero cần một fixture cô lập có thể kiểm tra overwrite setpoint mà không cho robot chuyển động, cùng phép kiểm có tiêu chí phanh định lượng trước khi dùng policy vòng kín. Quyền phát ở Transport vẫn dựa trên cô lập và topology quan sát được.
