# Đánh giá bộ lập đường toàn cục

Mở [báo cáo](report.html) để xem tám hình chính, đường đi của 390 bài toán và liên kết đến tệp của từng world. [Bộ hình PDF](figures/overview/global_planners.pdf) và [chú thích tiếng Anh](captions.txt) dùng cho luận văn.

## Phạm vi

- Dữ liệu đầu vào lấy từ thư mục navigation_scenarios_unique_v3. Chỉ nhận bộ có đủ SDF, YAML và PGM. Tệp open_validation_00_physics2ms_candidate.sdf là biến thể vật lý không có bộ bản đồ riêng.
- Đã chạy 39 world trong Gazebo Harmonic ở chế độ không giao diện. Có 37 bộ SDF và PGM khác nhau. Tập chính gồm 28 world kiểm thử, 280 bài toán. Hai world kiểm thử trùng validation được gắn nhãn overlap trong metrics. Xem worlds.csv để đối chiếu SHA-256.
- Mười cặp mỗi world được chọn trước khi chạy. Seed lấy từ SHA-256 ảnh. Lấy 700 cặp ứng viên từ vùng liên thông có khoảng cách tới tâm ô chướng ngại ít nhất 0,35 m, đầu mút ít nhất 0,55 m, khoảng cách thẳng ít nhất 1,2 m. Ưu tiên độ dài khác nhau và luân phiên tuyến thẳng rộng với tuyến thẳng đi gần hoặc qua vật cản. Các ngưỡng là trên lưới lấy mẫu, không phải chứng nhận hình học liên tục. Trong 280 bài toán chính, 140 đoạn thẳng có điểm lấy mẫu cách tâm ô cản dưới 0,25 m.
- Đã sửa sai lệch lượng tử hóa ở lần thử đầu. Dùng tọa độ origin + index × resolution + 0,0001 m cho hai trục, tránh sai số làm tròn ở biên ô. Sai số đầu đường lớn nhất đo được dưới 0,142 mm. Giữ ngưỡng kiểm tra 1 mm. Dữ liệu thử ban đầu nằm trong bản lưu trước khi hợp nhất và không tham gia tổng hợp.
- Robot được sinh tại gốc. TF map → base_footprint cố định theo giả thiết đứng yên. LiDAR tại gốc, obstacle layer bật, độ phân giải bản đồ 0,1 m. ROS bridge chỉ theo chiều Gazebo sang ROS. LiDAR được gắn thời gian hệ thống để phù hợp với Nav2 dùng use_sim_time=false. Có kiểm tra clock tăng, scan hữu hạn và odometry. Odometry không phải ground truth. Điểm Start được gán bằng use_start trong ComputePathToPose, không di chuyển hoặc dịch chuyển robot đến từng Start.
- Hai planner có cùng cấu hình NavFn ngoài use_astar. Mỗi ca chạy một lượt làm nóng, tiếp theo 30 lượt đo cho từng planner, đảo thứ tự sau mỗi cặp. Mỗi yêu cầu thực sự được gửi tới Nav2. Chỉ lưu đệm phép hậu kiểm khi chuỗi tọa độ và dữ liệu lưới trùng khớp.
- Thời gian trong hình là planning_time, tách khỏi latency_ms của action. Ba tiến trình mô phỏng song song trên cùng máy có thể ảnh hưởng thời gian. Không dùng các số này như chuẩn tốc độ tuyệt đối trên máy khác.
- Hậu kiểm dùng lưới vừa nhận trước từng yêu cầu. Mã băm trùng không đảm bảo NavFn không cập nhật lưới bên trong lúc xử lý. 23 cặp trong đợt gốc có mã băm khác nhau, gồm 12 cặp thuộc tập kiểm thử chính. Giữ tất cả để báo cáo tỷ lệ trả đường hợp lệ, chỉ dùng cặp khớp khi tính thời gian và hình học. Hai tuyến có nhiều hơn một chuỗi waypoint trên ít nhất một planner, nên lớp đường minh họa chỉ lấy một lượt, xem first_matched_run.
- Chỉ đánh giá global planner. Không chạy AMCL, local controller hay NavigateToPose. Không suy ra vận tốc, khả năng tránh va chạm hoặc tỷ lệ robot tới đích từ các hình.

## Dữ liệu và chỉ số

- `inputs/<family>/<world>/` chứa SDF, YAML, PGM và danh sách Start–Goal. `worlds.csv` xác định tập dữ liệu và các bản đồ trùng.
- `raw/baseline/<world>/` và `raw/expanded_nodes/<world>/` lưu hai lần đo riêng, có cả lượt làm nóng. Đợt đếm ô còn có `trace.npz`. Xem [cách đếm và kiểm tra NavFn](#đếm-ô-trong-navfn-1314).
- `metrics/measured.csv` có 46.800 dòng, gồm 23.400 dòng mỗi nguồn. Lọc theo `source`. Ô trống là trường không dùng cho nguồn đó. Mỗi cặp cùng nguồn, world, tuyến và số lượt gồm hai planner. Không ghép số lượt giữa hai đợt.
- `metrics/routes.csv` ghép 390 tuyến theo world và case. `metrics/summary.csv` tổng hợp theo split và family. Lấy dòng `test,all` cho kết quả chính. Trừ số lượt hợp lệ, mỗi tuyến đóng góp một trung vị. Phần trăm thay đổi được tính trên từng tuyến trước khi lấy trung vị. Các cột kết thúc bằng `reduction_pct` ghi phần trăm giảm dương khi A* xử lý ít ô hơn.
- `metrics/excluded_pairs.csv` liệt kê 23 cặp khác lưới ở baseline và 21 cặp ở expanded_nodes. Riêng tập test có 8.388 và 8.384 cặp khớp tương ứng trên 8.400. `metrics/world_audit.csv` ghi kiểm tra từng phiên. Hai thư mục con của metrics lưu bảng từng đợt.
- `figures/overview/` có 8 hình tiếng Anh ở dạng PDF, SVG, PNG 600 dpi và ảnh xem trước. `figures/detailed/<family>/<world>/` có 5 hình mỗi world. Mỗi hình chi tiết so sánh thời gian của hai tuyến và vẽ bản đồ tuyến thứ hai. Báo cáo HTML có đường đi và vùng tìm kiếm cho cả 390 tuyến. Bảng dùng trung vị, hình bản đồ dùng cặp khớp đầu tiên của từng đợt.

| Chỉ số | Nguồn | Diễn giải |
|---|---|---|
| Planning time | baseline | Thời gian Nav2 trả về, ms |
| Path length | baseline | Tổng độ dài đoạn nối các waypoint, m |
| Minimum clearance lower bound | baseline | Cận dưới tính từ đường tâm, chưa trừ bán kính robot, m |
| Valid path rate | baseline | Số đường hợp lệ chia tổng yêu cầu đã đo, kể cả cặp khác lưới |
| Integrated path cost | baseline | `cost_integral = mean_raw × length_m`. Tích phân xấp xỉ theo quy tắc hình thang trên costmap, đơn vị cost × m. Dùng để hậu kiểm, khác với potential nội bộ của NavFn |
| Expanded nodes | expanded_nodes | Số ô phân biệt NavFn lấy ra xử lý trong một yêu cầu |
| Cell visits | expanded_nodes | Tổng số lượt xử lý ô, gồm cả lần lặp |

## Đếm ô trong NavFn 1.3.14


Gọi nᵢ là số lượt gọi updateCell (Dijkstra) hoặc updateCellAstar (A*) trên ô i. Biến expanded_nodes đếm số ô có nᵢ > 0. Biến cell_visits là tổng nᵢ, đối chiếu với nc trong mã nguồn NavFn. repeat_visits là hiệu của hai số này. Cách đếm dựa trên ô được lấy ra xử lý. Một lượt có thể không làm giảm potential. Ô nguồn chỉ được khởi tạo không tự động được tính. Không suy ra số ô từ số waypoint.

- Bản riêng được tạo bằng build.sh từ đúng tag 1.3.14 của https://github.com/ros-navigation/navigation2/tree/1.3.14/nav2_navfn_planner. upstream.sha256 kiểm tra từng tệp. instrument.py thêm bộ đếm trong counter.hpp. Xem logs/expanded_nodes/counter.diff. Không sửa bản ROS trong /opt/ros.
- Mỗi yêu cầu ghi lại dữ liệu ngay tại NavFn::setCostmap, sau khi planner xóa cost của ô Start. raw/expanded_nodes/<world>/trace.npz có grid (uint8), visits (uint32) và header. Hai mảng đầu có kích thước 620 × 80 × 100. Chỉ số thứ nhất trùng thứ tự yêu cầu trong metrics.csv tại cùng world. Header gồm phiên bản bản ghi, cờ A*, rộng, cao, x và y của Start, x và y của Goal, nc. Chỉ số ô bắt đầu từ 0, hàng 0 ở phía dưới.
- Tệp metrics/expanded_nodes/measured.csv liệt kê từng lượt đã loại warm-up. Cột input_sha256 băm grid tại NavFn, khác grid_hash trong raw dùng lưới ROS công bố gần nhất. Chỉ dùng các cặp khớp input_sha256, cùng world, tuyến và số lượt để so sánh. Tệp metrics/expanded_nodes/excluded_pairs.csv liệt kê cặp bị loại. trace_index đánh số từ 0 và bao gồm vị trí của các lượt làm nóng trong mảng gốc.
- Tệp metrics/expanded_nodes/routes.csv dùng trung vị trên từng tuyến. Dijkstra_index và AStar_index chỉ tới cặp minh họa đầu tiên. Tệp metrics/expanded_nodes/summary.csv lấy trung vị giữa các tuyến. Mức giảm = 100 × (1 − A* / Dijkstra) trên mỗi tuyến trước khi tính trung vị. Có thể có trung vị nửa ô khi số mẫu chẵn.
- Nhóm test gồm 28 world sau khi tách 9 validation và 2 world trùng. Dữ liệu đầu vào trong inputs và worlds.csv. Quy trình robot đứng yên, quan sát một chiều, cùng các cặp Start–Goal và 30 lượt mỗi planner như lần đo gốc. Không bật local controller. Ba phiên Gazebo chạy song song trong domain riêng. Bộ đếm bổ sung chi phí xử lý và ghi tệp. Không suy diễn quan hệ nhân quả với thời gian từ đợt khác.
- build.sh biên dịch replay.cpp, ép liên kết đến thư viện gốc trong /opt/ros/jazzy. Mỗi yêu cầu được phát lại bằng lưới thật và tọa độ ô đã lưu. analyze.py kiểm tra mã băm tọa độ đường sau làm tròn 7 chữ số thập phân, tổng số lượt bằng nc, mã planner và hai đầu mút. Số ô phân biệt được tính trực tiếp từ ma trận số lượt của bản đo.

### Kiểm tra lần đo

Đã đối chiếu 24.180 yêu cầu gồm 780 lượt làm nóng với thư viện gốc. Tất cả khớp số lượt xử lý và mã băm đường. Tập chính có 8.384 cặp khớp lưới trong 8.400 cặp. Tổng cộng 21 cặp khác lưới trên 39 world. Lúc đóng 5 phiên sau khi đo, ROS launch phải dùng SIGKILL với Gazebo do quá thời gian chờ. Không có lỗi launch trước lệnh dừng. Không có tiến trình mô phỏng còn chạy sau khi kết thúc.

## Mã nguồn và cách chạy

Mã benchmark nằm trong [tools/global_planner](../src/robot_aplus_navigation/tools/global_planner). Xem [hướng dẫn đầy đủ](../src/robot_aplus_navigation/README.md) để chạy thử nghiệm mới. Các tệp log cũ giữ nguyên đường dẫn tại thời điểm thực hiện.

Từ gốc workspace, chạy các lệnh dưới đây để kiểm tra bộ kết quả, tạo lại từ dữ liệu thô trong một thư mục mới và đối chiếu.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
GPL=src/robot_aplus_navigation/tools/global_planner
python3 "$GPL/verify_report.py" --input Evaluation_GPL
python3 "$GPL/benchmark.py" --replay Evaluation_GPL --output Evaluation_GPL_replay
python3 "$GPL/verify_report.py" --input Evaluation_GPL_replay --reference Evaluation_GPL
```

Để chỉ vẽ lại, chạy `python3 "$GPL/plot_global_planner.py" --input Evaluation_GPL`. Lệnh này cập nhật hình, HTML và chú thích tại chỗ.
