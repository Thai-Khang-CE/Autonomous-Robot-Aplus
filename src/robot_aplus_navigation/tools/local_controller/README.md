# Đánh giá DWB, MPPI và RPP với A* và FollowPath

Từ thư mục gốc workspace, sau khi build workspace và có bộ dữ liệu Evaluation_GPL, chạy lệnh sau. Khi tiếp tục từ checkpoint, dùng đúng thư mục kết quả cũ.

```bash
bash src/robot_aplus_navigation/tools/local_controller/run.sh pilot --root Evaluation_LPC_025
```

Lệnh trên chỉ chạy pilot. Script `campaign.sh` chạy tiếp cả 4.200 lượt chính thức sau khi xác minh pilot. Mỗi bộ kết quả có khóa tiến trình. Công cụ xác minh lại SHA-256 của các đầu vào đã lưu khi tiếp tục. Giữ nguyên phiên bản ROS, package và bridge cho toàn bộ thí nghiệm. Dùng thư mục mới nếu thay đổi cấu hình. Không chạy song song phiên ROS khác trên cùng domain 84.

Sau khi kiểm tra dữ liệu, `report.py` tự tạo báo cáo tiếng Anh tại `<root>/metrics/<phase>/REPORT.md`, kể cả khi dùng `--partial`. Tệp này được tạo lại mỗi lần xuất. Báo cáo phân tích thủ công ở thư mục gốc và dữ liệu gốc vẫn được giữ nguyên. Dùng `figures.py` trong thư mục mã nguồn này để xuất biểu đồ tiếng Anh.

## Bộ chính thức 252 lượt

Sau khi xác minh pilot trong cùng thư mục kết quả, chọn `official252` để chạy 28 world test, mỗi world dùng tuyến 01, 02 và 08. Mỗi controller chạy một lần trên mỗi tuyến. Giữ nguyên cấu hình và đường A* cho cả bộ ba. Khi tiếp tục, dùng lại đúng thư mục và phiên bản công cụ đã chạy. Không dùng `campaign.sh` cho bộ 252 lượt.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
tools=src/robot_aplus_navigation/tools/local_controller
root=Evaluation_LPC_252
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 "$tools/report.py" pilot --root "$root" &&
python3 "$tools/benchmark.py" official252 --root "$root" &&
python3 "$tools/report.py" official252 --root "$root" &&
python3 "$tools/figures.py" official252 --root "$root"
```

## Cấu hình đã dùng cho LPC 840

Bộ kết quả LPC 840 dùng mô hình `lpc_simulation.urdf.xacro` và cấu hình Nav2 trong `config/lpc840/`. Khi tạo thư mục thử nghiệm mới, thêm `--lpc840` vào lệnh `benchmark.py` để dùng đúng bộ thông số DWB V3C-E, MPPI, RPP V2 và AMCL. Khi tiếp tục thư mục đã chạy, công cụ dùng cấu hình và SDF đã lưu trong manifest.

## Giao thức

1. Đọc các tuyến trong Evaluation_GPL/metrics/routes.csv. Đối chiếu cases.yaml và mã băm ảnh PGM, SDF với worlds.csv. Lưu Xacro đã mở rộng, robot SDF gắn 11 cảm biến tiếp xúc, bản đồ, tệp launch và cấu hình. Mọi lượt dùng vật lý của world gốc. Với thư mục mới, công cụ đối chiếu từng tâm ô của ảnh 0,10 m với các hộp vật cản trong SDF. Bản đồ Nav2 cho cả A* và AMCL được dựng từ chính các hộp đó ở 0,025 m, giữ nguyên gốc tọa độ và kích thước vật lý. Các tệp `<world>.source.yaml` và `<world>.pgm` giữ dữ liệu gốc. Nav2 đọc `<world>.map.yaml` và `<world>.nav.pgm`. Khi tiếp tục bộ cũ, công cụ dùng nguyên bản đồ và cấu hình đã lưu. Đường A* giữa hai độ phân giải có thể khác nhau.
2. Pilot gồm ba world validation_00 của open, narrow và indoor, các tuyến 01, 02, 08 và ba controller. Mỗi tổ hợp đo một lần. Kiểm tra đủ dữ liệu cho 27 lượt trước khi chuyển sang bộ chính thức. Thất bại của controller vẫn là kết quả hợp lệ.
3. Chế độ `official` dùng 280 tuyến thuộc split test, loại hai bản đồ indoor trùng validation. Với 5 lần lặp và 3 controller có 4.200 lượt. Luân phiên controller chạy trước. Mỗi bộ ba có cùng seed Gazebo, vị trí Start, Goal và yaw bằng 0 rad. Seed này không đảm bảo các luồng nội bộ AMCL hay MPPI giống hệt nhau.
4. Mỗi lượt dùng phiên Gazebo riêng, AMCL và Nav2 không ghép tiến trình. Robot đặt tại Start. Trong bộ mới, cấu hình riêng của benchmark tắt khởi tạo pose tự động. Sau khi AMCL active và có scan, initialize_amcl.py đặt pose đúng một lần với độ lệch chuẩn ban đầu 0,12 m và 0,10 rad. Bộ khởi tạo chờ bản tin /amcl_pose mới sau mỗi yêu cầu cập nhật khi đứng yên. Nav2 chờ TF trước khi khởi động các node điều hướng. Bộ cũ dùng lại trình tự theo cấu hình đã lưu. NavFn dùng planner_id AStar và use_astar=true. Gọi ComputePathToPose một lần cho mỗi tuyến và lưu các waypoint XY, quaternion ZW. Cả ba controller đọc cùng tệp trong paths. Kiểm tra hash trước khi tổng hợp. Không lập lại đường hay kích hoạt recovery. Đo chuyển động bằng pose model trong Gazebo. AMCL cung cấp định vị cho Nav2.
5. FollowPath dùng general_goal_checker (0,05 m và 0,08 rad trên pose định vị với cấu hình mới) và progress_checker. Thời gian tối đa theo giây mô phỏng là max(30, 3 × chiều dài đường / 0,25 + 10). Lượt đạt cần status 4, mã 0, không va chạm, có tiếp xúc sàn, sai số thật sau dừng ≤ 0,15 m và ≤ 0,15 rad. Độ dịch chuyển trong 4 khoảng mẫu cuối dưới 5 mm, thay đổi yaw dưới 0,01 rad. Cửa sổ sau action là 1 s mô phỏng.
6. Trạng thái collision, timeout, stuck (105), aborted, pose_error và unsettled được giữ trong mẫu số. Các lỗi trước action được lưu để chẩn đoán và thử lại có giới hạn. Nếu gián đoạn sau khi gửi action mà chưa lưu được kết quả, bộ chạy dừng để kiểm tra log. Chỉ chạy bù khi xác nhận mất dữ liệu do hạ tầng. Thư mục đã có result.json được bỏ qua sau đối chiếu. Mọi lần thử khác được liệt kê riêng trong infrastructure.csv.

## Đọc dữ liệu

- Với lượt mới, amcl_rmse_cm là RMSE vị trí XY của /amcl_pose tại các thời điểm có mẫu Gazebo bao quanh, dùng nội suy tuyến tính theo thời gian mô phỏng. Trường này để trống nếu không có mẫu phù hợp. Sai số bám đường và kết quả dừng vẫn dùng pose Gazebo.

- progress.json được cập nhật theo lượt bởi bộ chạy. pilot.log, official.log và raw lưu nhật ký và dữ liệu gốc. result.json là checkpoint ghi nguyên tử. Các tệp trong metrics và figures chia riêng pilot, official.
- trials.csv lưu từng kết quả. summary.csv có tỷ lệ thành công trên mọi lượt hợp lệ. Các thống kê chuyển động trong bảng này chỉ tính lượt đạt. Chỉ số tài nguyên và cảnh báo dùng mọi lượt. paired.csv của bộ chính thức ghép theo world, tuyến và lần lặp. So sánh chuyển động chỉ dùng cặp cùng đạt, tỷ lệ dùng tất cả các cặp. Khoảng tin cậy 95% lấy từ 5.000 lần bootstrap theo cụm world. Chênh lệch tỷ lệ được ghi theo thang 0–1.
- RMSE đo khoảng cách đến đoạn thẳng gần nhất trên đường A* tại mỗi mẫu pose, ds_rmse_cm dùng trọng số chiều dài, heading_rmse_deg dùng tiếp tuyến đoạn gần nhất. length_ratio là quãng đường thực chia chiều dài tham chiếu. Thời gian elapsed theo /clock, wall theo đồng hồ monotonic, total_s gồm khởi động và dừng, rtf bằng elapsed/wall.
- Khoảng hở là khoảng cách từ đa giác footprint chưa cộng padding đến các hộp tĩnh trong SDF ở mỗi mẫu, tính cả cửa sổ sau dừng. near đánh dấu dưới 5 cm. Va chạm dựa trên tiếp xúc vật lý ngoài sàn. contacts đếm bản tin tiếp xúc, tỷ lệ va chạm tính trên số lượt. interventions đếm chuyển trạng thái can thiệp của Collision Monitor.
- Tái lấy mẫu 20 Hz theo thời gian mô phỏng. Vận tốc thật tính từ pose và yaw đã bỏ gián đoạn tại ±π. Các lệnh vận tốc giữ giá trị gần nhất cho tới lần nhận tiếp theo. Gia tốc và jerk dùng sai phân. Đếm lần vào trạng thái đứng yên khi |v| < 0,01 m/s và |ω| < 0,05 rad/s. Đếm đảo chiều quay sau khi bỏ các mẫu |ω| ≤ 0,05 rad/s.
- cpu_pct và peak_rss_mb đo tiến trình controller_server qua /proc. 100% tương ứng một lõi. interval_* đo khoảng thời gian thực giữa các lần nhận cmd_vel_nav. misses đếm cảnh báo Control loop missed. Các chỉ số này không đo riêng thời gian tính toán bên trong plugin. Khi máy tải cao cần xem thêm rtf, cảnh báo và sai lệch thời gian giữa các nhóm.

Có thể tổng hợp tạm thời mà không thay đổi dữ liệu thô. Để tổng hợp chính thức, bỏ --partial sau khi đủ số lượt. Các hình quỹ đạo minh họa dùng world 00, tuyến 01, 02, 08 của lần lặp đầu.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
LPC=src/robot_aplus_navigation/tools/local_controller
python3 "$LPC/report.py" pilot --root Evaluation_LPC_025 --partial
python3 "$LPC/figures.py" pilot --root Evaluation_LPC_025
```
