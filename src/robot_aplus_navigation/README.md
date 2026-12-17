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

Việc kiểm chứng watchdog 300 ms và ngưỡng dừng 0,85 s thuộc luồng an toàn Stage C. Các test lập đường đứng yên trong mục này không đo hai ngưỡng đó.

## Chạy local controller trong Gazebo

Từ hai terminal đã source workspace, chạy mô phỏng rồi mở Nav2.

```bash
# Terminal 1
ros2 launch robot_aplus_simulation simulation.launch.py simulation_profile:=lpc
# Terminal 2
ros2 launch robot_aplus_navigation navigation.launch.py controller:=dwb rviz:=true
```

Profile `lpc` dùng mô hình của benchmark local controller. Runner Stage C dùng Xacro mặc định và tự thiết lập bridge lệnh, supervisor và bước arm watchdog.

Chọn **Nav2 Goal** trong RViz để robot bám đường. Launch mặc định dùng DWB.
Đổi `controller` thành `rpp` hoặc `mppi` khi khởi động lại Nav2.
Mỗi lần chạy nạp một plugin tên `FollowPath` từ `config/controllers/`.
`params_file` cung cấp phần cấu hình chung. Profile đã chọn thay toàn bộ
khối `FollowPath`. Khi so sánh, khởi động lại cùng world và chọn cùng goal.

Xem [giao thức benchmark A* và FollowPath](tools/local_controller/README.md) để chạy pilot và đánh giá trên các tuyến của Evaluation_GPL.

### Điều chỉnh khi tiếp cận đích

`general_goal_checker` dùng dung sai 0,05 m và 0,08 rad trên pose định vị.
Khi đánh giá trong Gazebo, đo thêm sai số tâm model và góc sau khi robot
dừng hẳn. Nếu thay đổi dung sai, kiểm tra các ràng buộc sau.

- Trong mô phỏng, AMCL dùng `likelihood_field`, tầm LiDAR 10 m và ngưỡng
  cập nhật 0,04 m hoặc 0,06 rad. Các hệ số nhiễu chuyển động đã thử trong
  Gazebo cần được hiệu chỉnh riêng khi có dữ liệu odometry trên robot thật.
- Với DWB, `FollowPath` chỉ tiến hoặc xoay để hạn chế lùi rồi kẹt khi
  đầu đường nằm sau robot. Hành vi `BackUp` của Nav2 được cấu hình riêng.
  Sau khi đảo chiều, ngưỡng đặt lại theo góc của `Oscillation` là 0,8 rad.
  Ngưỡng này hạn chế đảo chiều liên tục khi đường nằm phía sau. Critic vẫn
  có thể đặt lại theo quãng đường. Giữ nguyên bộ kiểm tra tiến độ.
  DWB dùng cùng ngưỡng XY khi chuyển sang `RotateToGoal`. `BaseObstacle`
  chấm chi phí tâm robot và `ObstacleFootprint` kiểm tra đường bao khi rẽ.
- MPPI chuyển từ `PathFollowCritic` sang `GoalCritic` ở 0,60 m và bắt đầu
  chấm hướng cuối ở 0,18 m. Giới hạn gia tốc mô hình dùng để dự đoán.
  `velocity_smoother` và Gazebo DiffDrive vẫn giới hạn lệnh thực thi.
- RPP giữ khoảng nhìn trước cố định 0,60 m và dùng `stateful: true` trong
  `FollowPath` để duy trì bước căn góc sau khi vào vùng đích. Cần đo lại
  sai số XY thực vì robot có thể dịch chuyển trong lúc xoay. Tốc độ xoay
  0,30 rad/s áp dụng cả lúc vào đường và lúc đến đích. Với giảm tốc
  0,8 rad/s², góc hãm lý tưởng là 0,056 rad, chưa tính độ trễ.
  Nếu bật chế độ theo vận tốc,
  giữ `min_lookahead_dist` lớn hơn dung sai XY để tránh xoay về hướng đích
  ngay khi bắt đầu di chuyển trên Nav2 Jazzy.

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

## So sánh global planner từ map và start–goal

Từ terminal đã source workspace, dùng map YAML và file các cặp start–goal.
Công cụ tự mở rồi đóng một Planner Server offline trong ROS domain riêng.

```bash
pkg=$(ros2 pkg prefix --share robot_aplus_navigation)
ros2 run robot_aplus_navigation compare_planners.py \
  --map "$pkg/maps/aplus_indoor.yaml" \
  --cases "$pkg/test/cases/indoor.yaml" \
  --output "$PWD/log/planner-report" \
  --runs 30 --warmup 1 --domain-id 84
```

Chọn domain còn trống và thư mục đầu ra mới. Map cần YAML có ảnh đi kèm,
origin yaw bằng 0 theo lưới costmap Nav2. Các tọa độ dưới đây dùng frame `map`,
đơn vị mét; thành phần thứ ba tùy chọn là yaw theo radian.

```yaml
frame_id: map
cases:
  - name: route_1
    start: [0.0, 0.0, 0.0]
    goal: [2.0, 2.0, 0.0]
    expected: success
  - name: blocked
    start: [0.0, 0.0]
    goal: [3.8, -2.8]
    expected: failure
```

`expected` nhận `success`, `failure` hoặc `any`; mặc định `success`.
Failure đúng kỳ vọng phải là lỗi hình học như goal ngoài map hoặc không có đường.
Lỗi TF, timeout và lỗi giao tiếp được ghi nhận riêng, không tính là từ chối đúng.
`--params-file` chọn cấu hình costmap/planner khác; hai ID Dijkstra và AStar cần
cùng tham số NavFn ngoại trừ `use_astar`. Công cụ đọc lại tham số runtime để kiểm tra.

Đầu ra gồm `metrics.csv` từng yêu cầu, `paths.csv` từng waypoint, `summary.csv`,
`report.html`, các hình trong `figures/`, log planner, bản sao input, snapshot lưới
và `manifest.json` ghi hash/cấu hình thực. Mỗi lượt được flush vào CSV ngay.
Warmup được giữ trong dữ liệu nhưng loại khỏi thống kê chính. Thời gian tính của
action thất bại được để trống; độ trễ action vẫn được đo. Std dùng n−1.

Báo cáo so sánh thời gian tính, độ trễ, độ dài, sai số endpoint, khoảng hở,
chi phí raw dọc đường, kết quả kiểm đường, chứng nhận vòng tròn footprint và độ lặp lại.
Mỗi hình so sánh một chỉ số giữa các ca, dùng hoàn toàn tiếng Anh và xuất cả PNG/PDF:

- `planning_time`: boxplot thời gian trả về trong `ComputePathToPose.planning_time`,
  kèm mọi mẫu đo và ngoại lệ; trục log khi tất cả thời gian dương.
- `path_length`: độ dài trung bình và SD; `clearance`: cận khoảng hở nhỏ nhất.
- `success_rate`: tỷ lệ trả đường, số lượt thành công/tổng lượt và kỳ vọng của từng ca.
- `case_*`: ảnh đường trên map, tách riêng khỏi thống kê thời gian.

Độ trễ action và costmap nằm trong phần chẩn đoán; sai số start/goal nằm trong bảng
hậu kiểm. Ca không có đường không nhận thời gian/độ dài bằng 0. Hình thời gian và chất lượng
chỉ hiện ca có ít nhất một đường thành công; nếu cả bộ thất bại, hiện N/A.
Các lượt lặp cùng cặp start–goal đo biến động runtime; muốn đánh giá tổng quát cần nhiều
cặp start–goal và nhiều map. Không gộp các lượt lặp thành các bài toán độc lập.

Cơ sở tham khảo:

- [Hsueh et al., PathBench (2022), mục 6–7, Hình 7–8](https://arxiv.org/abs/2203.03092):
  các chỉ số thời gian, độ dài, thành công, khoảng hở; biểu đồ phân bố và đánh đổi.
- [Sturtevant (2012), mục III, VI](https://www.cs.du.edu/~sturtevant/papers/benchmarks.pdf):
  công bố rõ map và bài toán; phân nhóm bài toán theo đặc tính.
- [Cohen, Şucan và Chitta (2012), mục IV–V](https://files.sucan.ro/ioan/files/pubs/benchmarks_iros2012.pdf):
  thống kê thời gian, chất lượng đường và thành công theo môi trường.

Bố cục một hình/một chỉ số và boxplot là lựa chọn cho dữ liệu của dự án; không sao chép
nguyên bộ chỉ số của paper. Khoảng hở ở đây là cận dưới nhỏ nhất, còn PathBench dùng
khoảng hở trung bình. Không lấy đường NavFn A* hay Dijkstra làm ground truth tối ưu
hình học trên costmap có inflation. Khi đo trên một bản đồ, công cụ không đo số ô mở rộng, bộ nhớ hay độ mượt.
Không thể suy ra các chỉ số đó từ số waypoint. Kết quả là của triển khai NavFn và cấu hình đã ghi.

Cận khoảng hở liên tục lấy tới các ô occupied/unknown và biên map. Nếu cho phép unknown,
tâm đường có thể hợp lệ theo policy trong khi footprint vẫn chưa được chứng nhận.
Một đường không đạt cận vòng tròn chưa đủ để kết luận polygon ở mọi góc đều va chạm.
Các điểm lấy mẫu có cost 253 bị loại. Phép lấy mẫu cost không chứng minh liên tục
mọi ô inflation mà đoạn đường đi qua. Đây là benchmark lập đường hình học.

Có thể vẽ lại từ dữ liệu đã thu bằng lệnh sau.

```bash
python3 "$pkg/tools/global_planner/plot_plans.py" --input log/planner-report --output log/planner-report-rendered
```

## Benchmark nhiều world trong Gazebo

Chạy từ thư mục gốc của workspace Ubuntu 24.04 sau khi build gói. Dùng ROS 2 Jazzy, Gazebo Harmonic và NavFn 1.3.14. Cần có `g++`, `curl` và colcon. Lần đo đầu cần mạng để lấy mã NavFn theo phiên bản đã ghim. Các tệp nguồn được đối chiếu SHA-256 trước khi thêm bộ đếm. Thư mục biên dịch là `build/gpl_benchmark/`. Bản đếm ô chỉ được nạp trong tiến trình con của đợt thứ hai.

### Chạy hai đợt đo mới

Đặt `WORLDS` trỏ tới thư mục `navigation_scenarios_unique_v3` có các bộ SDF, PGM và `.map.yaml` cùng tên. Bộ chuẩn có 39 world thuộc ba nhóm open, indoor và narrow. Lưới 100 × 80 ô, kích thước ô 0,1 m. Ba world `*_held_out_test_00` được dùng cho các hình minh họa. Mỗi yêu cầu đặt Start qua `ComputePathToPose`. Robot đứng yên tại gốc, không chạy local controller.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
GPL=src/robot_aplus_navigation/tools/global_planner
WORLDS=/mnt/c/Users/hailo/Downloads/worlds/worlds/navigation_scenarios_unique_v3
python3 "$GPL/benchmark.py" --worlds "$WORLDS" --output Evaluation_GPL_new \
  --pairs 10 --runs 30 --warmup 1 --jobs 3
```

Chọn thư mục đầu ra mới hoặc trống để giữ nguyên dữ liệu đã đo. Dải ROS_DOMAIN_ID mặc định là 60–98 cho 39 world. Có thể đổi số đầu bằng `--domain-id`. Tham số `--jobs` quy định số phiên Gazebo song song và số tiến trình vẽ. Tải máy có thể ảnh hưởng kết quả thời gian. Nếu lệnh dừng, xem `logs/<source>/worker_*.log` và `raw/<source>/<world>/launch.log`.

### Tái tạo từ dữ liệu đã lưu

`--replay` sao chép `inputs/`, `worlds.csv` và `raw/` sang thư mục mới, kiểm tra đường đi và phát lại các yêu cầu đếm ô bằng thư viện NavFn gốc. Công cụ tính lại CSV, vẽ hình, tạo HTML, kiểm tra và đóng gói ZIP. Không khởi động Gazebo. Số lượt đo lấy từ manifest đã lưu.

```bash
python3 "$GPL/benchmark.py" --replay Evaluation_GPL --output Evaluation_GPL_replay
python3 "$GPL/verify_report.py" --input Evaluation_GPL_replay --reference Evaluation_GPL
```

Dùng `--reference` khi hai báo cáo xuất phát từ cùng dữ liệu thô và cùng môi trường vẽ. Phép so sánh bỏ qua thời điểm tạo PDF, SVG và mã định danh ngẫu nhiên trong SVG. Khi kiểm tra một báo cáo độc lập, bỏ `--reference` và chỉ dùng `--input`.

### Chỉ vẽ lại hình

```bash
python3 "$GPL/plot_global_planner.py" --input Evaluation_GPL
```

Lệnh này cập nhật hình, chú thích và HTML trong bộ kết quả đã có. Thêm `--overview-only` để chỉ xuất tám hình tổng quan và PDF chung. Lệnh vẽ riêng không cập nhật ZIP.

### Phân công giữa các tệp

| Tệp trong `tools/global_planner/` | Chức năng |
|---|---|
| `benchmark.py` | Điều phối hai đợt đo, kiểm tra và đóng gói |
| `prepare_scenarios.py` | Tạo danh sách world và cặp Start–Goal xác định theo mã băm bản đồ |
| `collect_worlds.py`, `stationary.launch.py` | Khởi động Gazebo, gửi yêu cầu và lưu dữ liệu gốc |
| `compare_planners.py`, `plan_metrics.py`, `plot_plans.py` | Benchmark một bản đồ và các hàm đo, thống kê dùng chung |
| `audit.py`, `expanded_nodes/analyze.py` | Kiểm tra đường, lưới và số ô xử lý cho từng nguồn |
| `analyze_results.py` | Ghép thống kê theo world và tuyến, giữ riêng từng đợt đo |
| `plot_global_planner.py` | Vẽ hình và tạo báo cáo luận văn |
| `verify_report.py` | Kiểm tra kết quả và đối chiếu với bản tham chiếu |

Đợt gốc dùng mã băm costmap ROS ngay trước yêu cầu. Đợt đếm ô dùng lưới tại NavFn. Số ô mở rộng đếm mỗi ô được xử lý một lần trong một yêu cầu. Cell Visits tính mọi lần xử lý, kể cả lặp lại. Việc khởi tạo ô nguồn không tự động tính là một lần xử lý. Chỉ so sánh từng cặp cùng đợt có lưới khớp. Tỷ lệ đường hợp lệ dùng mọi lượt đo của đợt gốc.
