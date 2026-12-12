# Robot Aplus Nav2

## Chạy local controller trong Gazebo

Từ hai terminal đã source workspace, chạy mô phỏng rồi mở Nav2.

```bash
# Terminal 1
ros2 launch robot_aplus_simulation simulation.launch.py
# Terminal 2
ros2 launch robot_aplus_navigation navigation.launch.py controller:=dwb rviz:=true
```

Chọn **Nav2 Goal** trong RViz để robot bám đường. Launch mặc định dùng DWB.
Đổi `controller` thành `rpp` hoặc `mppi` khi khởi động lại Nav2.
Mỗi lần chạy nạp một plugin tên `FollowPath` từ `config/controllers/`.
`params_file` cung cấp phần cấu hình chung. Profile đã chọn thay toàn bộ
khối `FollowPath`. Khi so sánh, khởi động lại cùng world và chọn cùng goal.
