# B21 — Xác minh LaserScan trong Gazebo

Thử trên Ubuntu WSL2, ROS Jazzy và Gazebo Harmonic 8.15.0. Phép thử dùng scan thật ở trạng thái đứng yên. [Báo cáo chấp nhận](gazebo_safety_acceptance.md)

## Quy ước no-return

Worker và supervisor có tham số ROS `laser_inf_is_no_return`, mặc định **false**. Chỉ bật cho nguồn LaserScan đã xác minh. Khi bật, adapter chuyển **chỉ** `+Inf` thành `range_max`, sau đó chọn tám tia và chuẩn hóa theo clip 3,5 m đã dùng khi huấn luyện. Supervisor áp cùng quy ước khi kiểm tra khoảng trống trên toàn scan. Không thay đổi không gian observation 11D hoặc checkpoint.

NaN, −Inf, giá trị hữu hạn ngoài [range_min, range_max], frame sai và scan thiếu coverage vẫn bị loại. Không có scan/pose hoặc TF thì không forward. Sensor stamp cũ, receipt age cũ, clock không tiến và skew scan–odom vẫn được kiểm tra độc lập. Giá trị hữu hạn gần hơn ngưỡng clearance vẫn kích hoạt dừng, kể cả các tia còn lại là `+Inf`. Ca unit test kiểm tra các nhánh này với tham số bật.

Ở tầng ROS, odom đôi khi đến trước TF cùng timestamp. Snapshot giữ tối đa tám mẫu odom và chọn mẫu mới nhất có TF tại **chính** timestamp của nó, không đợi TF. Tuổi và skew vẫn được đánh giá theo timestamp/receipt gốc. Test xác nhận dùng đúng mẫu cũ đã ghép TF khi mẫu mới nhất chưa có transform.

## Kết quả trực tiếp

| Môi trường | Kỳ vọng | Đo được |
|---|---|---|
| `baseline.sdf` trống | Không có bề mặt trong mặt phẳng quét, 360 no-return | **PASS** · 360/360 `+Inf`. Adapter mặc định từ chối. Profile bật no-return cho tám giá trị 1,0 và guard minimum 10,0 m. |
| `motion_safety_fixture.sdf` | Bốn mặt tường trong cách origin 1,1 m, quét 360 tia có return hữu hạn | **PASS** · 360/360 hữu hạn. Tia gần hướng trước ở 0,008751 rad đo 1,100067 m, kỳ vọng 1,100042 m. |
| Toàn scan fixture | Range lý thuyết `1,1/max(|cos θ|,|sin θ|)`, sai số max chấp nhận 0,025 m | **PASS** · MAE 0,001605 m, sai số lớn nhất 0,005791 m. |

Tường trước có tâm X=1,2 m, bề dày 0,2 m và cao 0,6 m, cắt mặt phẳng LiDAR ở độ cao danh nghĩa 0,190 m. Thử nghiệm không suy ra an toàn với nguồn scan khác hoặc vật thấp ngoài mặt phẳng LiDAR.

Lệnh chính là `timeout -k 12s 50s python ai/scripts/qualify_gazebo_stop.py --phase empty_scan --output …` và phase `preflight`. Cả hai thoát 0. Log ở `~/robot_aplus_ws/motion_safety_evidence/{verified_empty_scan,final_preflight}.log`.
