# Robot Aplus Nav2

## Kiểm thử ngoại tuyến

```bash
ros2 launch robot_aplus_navigation global_planning.launch.py offline_test:=true rviz:=true
```

Chế độ offline dùng transform thử nghiệm `map → base_link` và map mặc định. Có thể chỉ định map khác bằng `map:=/đường/dẫn/map.yaml`. Bộ kiểm thử và bản đồ tổng hợp nằm trong `test/` và `maps/fixtures/`. Các fixture gồm lối mở, vật cản giữa đường, vùng bị chia cắt, mê cung, nhiều lối đi và hành lang hẹp. Chạy toàn bộ suite bằng `bash $(ros2 pkg prefix --share robot_aplus_navigation)/test/run_offline.sh /tmp/nav2-fixtures`. Kết quả được ghi ra thư mục truyền vào, không nằm trong source package.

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

## SLAM bằng LiDAR trong Gazebo

Sau khi mở mô phỏng ở terminal riêng, chạy đồng thời SLAM và Nav2 bằng lệnh sau.

```bash
ros2 launch robot_aplus_navigation navigation.launch.py slam:=true rviz:=true
```

SLAM Toolbox dùng `config/slam.yaml` để tạo `/map` và TF `map → odom`.
Chọn goal trong vùng đã quan sát trên RViz để đi quanh môi trường.
`slam_params_file:=/absolute/path/slam.yaml` cho phép dùng cấu hình lập bản đồ khác.

Để chỉ khởi động phần lập bản đồ cùng map saver, dùng launch độc lập sau.

```bash
ros2 launch robot_aplus_navigation slam.launch.py
```

Chọn một trong hai lệnh trên cho mỗi phiên để có một node SLAM Toolbox.
Cả hai launch cần robot, `/scan`, `/odom`, TF và `/clock` từ mô phỏng.

Trong terminal đã source cùng môi trường ROS, lưu bản đồ đang tạo.

```bash
mkdir -p ~/maps
ros2 run nav2_map_server map_saver_cli -f ~/maps/aplus_slam
```

Đóng phiên SLAM trước khi dùng bản đồ vừa lưu với AMCL.

```bash
ros2 launch robot_aplus_navigation navigation.launch.py map:=$HOME/maps/aplus_slam.yaml rviz:=true
```

Khởi tạo pose AMCL theo vị trí robot thực tế. Nếu giữ mô phỏng đang chạy,
có thể dùng `set_initial_pose:=false` rồi đặt **2D Pose Estimate** trong RViz.

### Kiểm chứng và tiếp tục lập bản đồ

Trong terminal cùng ROS domain với phiên Gazebo/SLAM đang chạy, kiểm tra lifecycle,
map, scan và TF tại thời điểm scan, rồi lưu map cùng pose graph bằng lệnh sau.

```bash
pkg=$(ros2 pkg prefix --share robot_aplus_navigation)
python3 "$pkg/test/verify_slam.py" "$PWD/log/slam-check"
```

Lưu map YAML/PGM phục vụ map server và AMCL. Pose graph `.posegraph`/`.data`
phục vụ tiếp tục mapping. Để tiếp tục từ graph, đặt `map_file_name` thành đường
dẫn tuyệt đối của graph (bỏ phần mở rộng) trong block `slam_toolbox.ros__parameters`
của một bản sao `slam.yaml`, rồi chỉ định `map_start_pose: [x, y, yaw]` theo vị trí
robot thực tế khi mở lại. Truyền bản sao đó qua `slam_params_file`.

Map saver dùng `autostart_node` có sẵn của Nav2 để tự configure/activate.
`autostart:=false` giữ cả mapper và map saver ở trạng thái unconfigured.
Tham số map saver nằm trong `slam.yaml`. `restamp_tf` giữ TF hiệu chỉnh map cập nhật
theo ROS clock; kiểm tra tuổi scan và collision monitor vẫn cần dữ liệu cảm biến mới.
Bộ lọc scan xét cả dịch chuyển 0,2 m và góc quay 0,2 rad để giữ scan khi quay tại chỗ.
Progress checker của Nav2 xét cả dịch chuyển và góc quay khi đánh giá tiến triển.

Vật thể tuần tra có thể để lại vệt occupied trong map SLAM. Kiểm chứng map nền cần
phân biệt hình học tĩnh với vùng vật động. Việc bật `do_loop_closing` hoặc quay về
vị trí cũ chưa đủ chứng minh một loop đã được thuật toán chấp nhận.
