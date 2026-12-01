# B02 — Đối chiếu cảm biến 2D và LaserScan

Stage A giữ observation 11 phần tử theo thứ tự tám tia CCW từ góc 0°, khoảng cách goal chuẩn hóa, rồi sin/cos của bearing. B0 so sánh ba cách tính range: tám tia chính xác của môi trường 2D, tia LaserScan gần nhất về góc, và min trên vùng ±22,5° quanh từng hướng. Mọi range trong phép đo được clip 3,5 m trước khi tính MAE trên tám phần tử. Sai số theo observation bằng sai số mét chia 3,5.

## Kết quả

| Kịch bản | Tia gần nhất so với 2D MAE / max (m) | Min vùng so với 2D MAE / max (m) | Tia gần nhất so với min vùng MAE / max (m) |
|---|---:|---:|---:|
| Phòng trống, robot ở tâm | 0,000022 / 0,000115 | 0,124209 / 0,251350 | 0,124188 / 0,251350 |
| Robot xoay cạnh tường | 0,009319 / 0,044982 | 0,342966 / 1,290729 | 0,351970 / 1,335712 |
| Vật cản giữa hai hướng policy | 0,003893 / 0,018748 | 0,540739 / 2,361929 | 0,543085 / 2,361929 |
| Vật thấp dưới mặt phẳng quét | 0,341393 / 2,700000 | 0,582998 / 2,700000 | 0,247844 / 0,669343 |
| Giả định sai về origin, lệch X 0,15 m | 0,073928 / 0,215081 | 0,239447 / 0,943070 | 0,275872 / 0,943070 |
| Scan indoor Gazebo đã ghi | NOT RUN | NOT RUN | 0,559483 / 1,269811 |

Năm ca đầu là tổng hợp. Ca vật thấp bỏ vật đó khỏi mô hình mặt phẳng quét để đo tác động, không mô phỏng ray tracing Gazebo. Ca lệch 0,15 m đưa scan lệch origin qua bộ xử lý như thể đồng tâm để lượng hóa sai số nếu bỏ qua extrinsics. Runtime thực tế từ chối mount dịch XY. Scan indoor lúc 4,0 s có đủ 360 tia. Odom ghi riêng ở 4,98 s và không có cảnh ray-cast 2D đối sánh. Sai số 0,559483 m là khác biệt giữa hai phương pháp trên cùng scan, tương đương MAE 0,159852 trong observation.

## Hình học và lựa chọn

- Xacro đã expand xác nhận `base_footprint → base_link` là (0,0,0,065) m và `base_link → lidar_link` là (0,0,0,125) m, cả hai RPY zero. Mặt phẳng LiDAR cao 0,190 m so với footprint danh nghĩa. XY đồng tâm trên mô hình hiện tại. Môi trường số lấy tia từ tâm đĩa, không có chiều cao. Vật thấp có thể không hiện trong scan dù ở trong vùng va chạm.
- Scan có khoảng góc [−π,+π] bao gồm hai đầu, bước khoảng 1,0028°. Sai lệch lượng tử hóa lớn nhất đo tại tám hướng là 0,501391° cho scan đã ghi. Adapter dùng góc trong metadata, xử lý seam và scan đảo. Range gần 0,08 m và xa 10 m theo Xacro. Tám phần tử vẫn dùng normalization 3,5 m. Goal dùng `6√2`, rồi sin/cos.
- Giữ tia gần nhất cho policy để gần phân phối 2D. Supervisor kiểm tra minimum trên toàn scan để có thể dừng vì vật cản giữa các tia policy. Điều này vẫn không giải quyết occlusion, vật ngoài mặt phẳng quét hay hiệu năng điều hướng. Cần bộ cặp scan/odom/TF đồng timestamp và hình học đối sánh để đo chênh lệch live.

## Tái lập và bằng chứng

```bash
python ai/scripts/compare_sensor_models.py \
  --scan "$HOME/robot_aplus_ws/setup-logs/scan-indoor-default.yaml"
xacro src/robot_aplus_description/urdf/mobile_robot.urdf.xacro
```

Cả hai phép đo hoàn tất với exit 0. Scan gốc SHA-256 `6986a3d3702d7cc1b1728346d3928087a97ce4cf5a2639cae203561d599ec521`. JSON và URDF expand nằm trong `~/robot_aplus_ws/stage_b0_evidence/`. Không chạy lại Gazebo để tạo dữ liệu mới.
