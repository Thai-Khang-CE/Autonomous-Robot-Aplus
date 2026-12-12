# Robot Aplus Nav2

Gói này cung cấp map server, AMCL cho mô phỏng trong nhà, NavFn `ComputePathToPose`, cấu hình global costmap và RViz để xem đường. Node goal chỉ gọi action lập đường. Launch mô phỏng cho chế độ này chỉ bridge dữ liệu từ Gazebo sang ROS.

## Chạy tích hợp

```bash
cd ~/robot_aplus_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to robot_aplus_navigation
source install/setup.bash
ros2 launch robot_aplus_navigation stationary_planning.launch.py
```

Trong RViz chọn **2D Goal Pose**. Goal gửi vào `/planning/goal`; action `/compute_path_to_pose` trả đường Dijkstra lên `/planning/path/Dijkstra` và A* lên `/planning/path/AStar`. Chọn một planner bằng launch argument `planner:=Dijkstra` hoặc `planner:=AStar`. Mặc định `both` lần lượt gọi cả hai. Nhấn Ctrl+C để dừng launch.

Launch tích hợp nạp world trong nhà, robot đứng yên, scan, odometry, AMCL, map và planner. Nó yêu cầu TF `map → odom → base_footprint → base_link → lidar_link`. Với hệ thống thực tế, thay launch mô phỏng bằng launch của đội tích hợp, cung cấp các frame và `/scan` tương ứng, rồi gọi `global_planning.launch.py` với cùng map và file tham số.

## Thành phần tích hợp

- `config/nav2_params.yaml` định nghĩa footprint, global costmap và các planner ID `GridBased`, `Dijkstra`, `AStar`. `GridBased` giữ tương thích với caller cũ.
- `launch/global_planning.launch.py` khởi động map server, planner server, lifecycle manager, goal handler và RViz tùy chọn. Tham số `localize:=true` bật AMCL.
- `launch/stationary_planning.launch.py` kết nối launch trên với mô phỏng trong nhà, AMCL và bridge chỉ đọc dữ liệu cảm biến/odometry.
- `rviz/planning.rviz` hiển thị map, costmap, footprint, scan, TF, robot và hai đường.
- `tools/planning_goal.py` nhận goal và chỉ gọi action `ComputePathToPose`. Nó không gọi action điều hướng hay điều khiển vận tốc.
- `maps/aplus_indoor.yaml` là map tĩnh ground truth từ collision geometry của world mô phỏng, không phải map SLAM.

Global costmap dùng frame `map`, footprint đa giác lấy từ hình học thân và bánh, Static Layer, Obstacle Layer từ `/scan`, rồi Inflation Layer. Footprint và padding được giữ trong cấu hình để đội tích hợp thay theo mô hình robot đã thống nhất. `GridBased`/`Dijkstra` dùng NavFn với `use_astar: false`; `AStar` dùng cùng plugin với `use_astar: true`.

## Kiểm thử ngoại tuyến

```bash
ros2 launch robot_aplus_navigation global_planning.launch.py offline_test:=true rviz:=true
```

Chế độ offline dùng transform thử nghiệm `map → base_link` và map mặc định. Có thể chỉ định map khác bằng `map:=/đường/dẫn/map.yaml`. Bộ kiểm thử và bản đồ tổng hợp nằm trong `test/` và `maps/fixtures/`. Các fixture gồm lối mở, vật cản giữa đường, vùng bị chia cắt, mê cung, nhiều lối đi và hành lang hẹp. Chạy toàn bộ suite bằng `bash $(ros2 pkg prefix --share robot_aplus_navigation)/test/run_offline.sh /tmp/nav2-fixtures`. Kết quả được ghi ra thư mục truyền vào, không nằm trong source package.

Bộ test indoor chạy kiểm tra `GridBased` trong `test/benchmark.py` trước khi đo
Dijkstra và A*. Kết quả kiểm tra lối cửa và đích bị chiếm nằm trong
`GridBased.csv` và `regression.log`. Để đối chiếu bản đồ với hình học SDF, chạy
từ gốc workspace.

```bash
pkg=$(ros2 pkg prefix --share robot_aplus_navigation)
python3 "$pkg/test/verify_map.py" src/robot_aplus_simulation/worlds/aplus_indoor_world.sdf \
  "$pkg/maps/aplus_indoor.yaml" log/map-check
```

## Phạm vi tích hợp

Planner cung cấp đường hình học holonomic. Nó không bật controller, `NavigateToPose`, hay thực thi đường. Bridge thông thường của mô phỏng vẫn giữ nguyên chế độ hoạt động mặc định. Launch `stationary_planning` chọn route dữ liệu một chiều để phiên lập đường không nhận lệnh `/cmd_vel` từ ROS.

Trong checkout hiện tại chưa có Motion Gate để xác minh watchdog 300 ms và ngưỡng dừng 0,85 s. Hãy đánh dấu kiểm chứng hai ngưỡng đó là **BLOCKED** cho đến khi thành phần gate được tích hợp.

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
