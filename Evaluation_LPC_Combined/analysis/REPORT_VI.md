# Phân tích benchmark 840 lượt theo môi trường

Benchmark gồm 280 tuyến trên 28 world, mỗi tuyến chạy một lượt với DWB V3C-E, MPPI và RPP V2. Ba controller dùng chung đường NavFn A*, seed Gazebo, start–goal và deadline trên từng tuyến. Indoor gồm 8 world và 80 tuyến. Narrow và Open mỗi nhóm gồm 10 world và 100 tuyến. Tổng cộng 836/840 lượt đạt và không ghi nhận va chạm.

## Cách đọc kết quả

- Tỷ lệ đạt tính trên toàn bộ tuyến. Một lượt đạt cần FollowPath thành công trong thời hạn, robot dừng ổn định, không va chạm và sai số Gazebo ≤ 15 cm và ≤ 0,15 rad. Ngưỡng chặt yêu cầu thêm sai số vị trí ≤ 5 cm và góc ≤ 0,08 rad.
- Thời gian, RMSE bám đường, sai số đích, jerk và CPU trong bảng là trung bình trên các tuyến cả ba cùng đạt. Cách tính này đối chiếu cùng kịch bản cho từng controller. Các lượt lỗi vẫn được tính trong tỷ lệ đạt.
- Khoảng tin cậy 95% cho chênh lệch là bootstrap theo cụm world với 10.000 mẫu và dùng chênh lệch ghép theo tuyến. Các tuyến cùng world chia sẻ hình học và vật cản. Khoảng tin cậy của thứ hạng tỷ lệ đạt trong benchmark gộp chạm hoặc chứa 0.

| Môi trường | Controller | Đạt | Đạt chặt | Thời gian (s) | RMSE đường (cm) | XY cuối (cm) | Yaw cuối (°) | Jerk RMS (m/s³) | CPU (% một lõi) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Indoor · 79 tuyến chung | DWB V3C-E | 80/80 | 35/80 | 45,04 | 3,74 | 4,94 | 1,12 | 3,42 | 54,41 |
| | MPPI | 79/80 | 76/80 | 35,40 | 2,73 | 2,49 | 1,27 | 0,70 | 66,64 |
| | RPP V2 | 80/80 | 34/80 | 40,04 | 4,02 | 5,10 | 2,98 | 0,65 | 42,53 |
| Narrow · 98 tuyến chung | DWB V3C-E | 99/100 | 42/100 | 45,88 | 3,46 | 5,34 | 1,19 | 3,27 | 55,67 |
| | MPPI | 99/100 | 93/100 | 39,41 | 2,56 | 2,63 | 1,09 | 0,71 | 65,87 |
| | RPP V2 | 100/100 | 44/100 | 40,74 | 3,82 | 5,27 | 3,01 | 0,77 | 43,27 |
| Open · 99 tuyến chung | DWB V3C-E | 99/100 | 44/100 | 36,05 | 3,07 | 5,34 | 1,24 | 3,40 | 57,57 |
| | MPPI | 100/100 | 95/100 | 31,24 | 2,62 | 2,67 | 1,32 | 0,72 | 69,37 |
| | RPP V2 | 100/100 | 39/100 | 36,34 | 3,39 | 5,41 | 2,11 | 0,57 | 43,79 |

![So sánh ba controller theo môi trường](environment_comparison.png)

## Indoor

MPPI giảm 9,63 s so với DWB V3C-E trên các tuyến chung, với khoảng tin cậy 95% từ 7,90 đến 11,12 s. MPPI cũng giảm 4,64 s so với RPP V2, với khoảng 3,87–5,73 s. Thời gian xoay tại chỗ trung bình của MPPI là 1,52 s, so với 7,66 s của DWB và 8,99 s của RPP. Điều này phù hợp với lợi thế vừa tiến vừa đổi hướng của các chuỗi lệnh dự đoán. Sai số vị trí cuối của MPPI gần bằng nửa hai cấu hình còn lại. RPP mượt nhất theo jerk tuyến tính và dùng CPU thấp nhất. DWB bám đường sát hơn RPP và đạt sai số góc thấp hơn.

Lượt MPPI lỗi là indoor_held_out_test_07_route_04. Robot từng tới cách đích thật 3,14 cm, sau đó lùi và căn hướng. Mẫu AMCL cuối có khoảng cách tới đích 6,56 cm, ngoài dung sai 5 cm, và lệch ground truth 15,53 cm tại cùng thời điểm. Lệnh tiến và xoay cuối lượt giảm gần 0 trước mã 105. Đây là thất bại cục bộ ở pha căn đích. RMSE AMCL trung bình trên các tuyến chung dao động 2,14–2,47 cm giữa ba cấu hình, nên giá trị trung bình theo môi trường có thể che khuất sai lệch ngắn ở cuối tuyến.

## Narrow

RPP đạt 100/100, DWB và MPPI cùng đạt 99/100. MPPI bám đường sát nhất và có 93/100 lượt đạt chặt. Lợi thế thời gian của MPPI so với RPP chỉ 1,33 s, khoảng tin cậy 0,71–1,90 s. DWB chậm hơn MPPI 6,47 s, khoảng 5,54–7,41 s, và có jerk tuyến tính cao hơn khoảng 4,6 lần. Khoảng hở nhỏ nhất quan sát trên toàn nhóm là 21,93 cm với DWB, 17,77 cm với MPPI và 23,51 cm với RPP. Cả ba ghi nhận 0 va chạm và 0 lượt dưới ngưỡng khoảng hở 5 cm. Các giá trị nhỏ nhất phản ánh trường hợp cực trị trên bộ thử.

MPPI kẹt trên narrow_held_out_test_00_route_02, còn cách đích 1,18 m. Lệnh phát từ controller đã gần bằng 0 trong 10 s cuối. V1 cũng kẹt gần vị trí này với cùng đường và seed. DWB kẹt trên narrow_held_out_test_01_route_05 ở giây 10,04, còn cách đích 6,01 m. Trong 10 s đầu, robot dịch chuyển tối đa 2,43 cm và quay khoảng 7,11 rad theo một chiều. Trung vị lệnh tiến là 0,00875 m/s, lệnh góc −0,70 rad/s. Log xác nhận mã 105. Các bản ghi này mô tả quỹ đạo và lệnh thực tế. Trạng thái mốc của tiến độ checker và điểm từng critic chưa được ghi liên tục nên còn giới hạn khi giải thích nguyên nhân kích hoạt 105 trong lúc yaw đang thay đổi.

## Open

MPPI và RPP đạt 100/100. MPPI nhanh hơn DWB 4,81 s và RPP 5,09 s, với khoảng tin cậy lần lượt 4,06–5,62 và 4,54–5,72 s. DWB và RPP chênh 0,29 s, khoảng tin cậy cho DWB trừ RPP là −1,32 đến +0,74 s. RPP mượt nhất và có CPU thấp nhất. Yaw cuối của RPP giảm còn 2,11° và toàn bộ 100 lượt đạt riêng ngưỡng góc. Tỷ lệ đạt chặt 39/100 trong nhóm này được giới hạn bởi điều kiện XY.

DWB timeout trên open_held_out_test_04_route_02 ở 56,49 s. Trong 40 s đầu, robot chỉ lệch tối đa 12,4 cm khỏi vị trí xuất phát dù tổng góc quay đạt 10,21 rad. DWB đã tiến hơn ở nửa sau nhưng còn cách đích 1,10 m khi hết hạn. Khoảng hở trung bình của giá trị nhỏ nhất theo lượt trên các tuyến chung vào khoảng 58–60 cm cho cả ba cấu hình. Môi trường Open cũng có đường tham chiếu ngắn hơn trung bình, nên thời gian thấp hơn phản ánh cả hình học lẫn chiều dài tuyến.

## Cơ chế và cách trình bày trong luận văn

- **DWB V3C-E** dùng LimitedAccelGenerator, cửa sổ vận tốc 0,35 s, dự phóng 1,4 s và chấm điểm ứng viên bằng các critic. Cấu hình này cho RMSE đường trung gian và yaw cuối thấp ở Indoor và Open. Việc chọn lệnh từ mẫu rời rạc, cùng các pha xoay và tiến, phù hợp với jerk cao hơn đã đo. Benchmark đánh giá cả cấu hình và chuỗi thực thi, chưa tách tác động của từng critic hay bước lấy mẫu. [Nav2 Jazzy DWB](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/dwb_controller/)
- **MPPI** đánh giá 2.000 chuỗi điều khiển, với 56 bước 0,05 s, tương ứng dự phóng 2,8 s. Chi phí quỹ đạo gồm bám và tiến dọc đường, vị trí và hướng đích, chi phí vật cản. Kết quả của cấu hình này cho thấy ưu thế về thời gian, XY, RMSE đường và tỷ lệ đạt chặt, cùng chi phí CPU cao nhất. Hai lượt mã 105 cho thấy cần xem riêng lỗi mất tiến độ ngoài các số trung bình. [Nav2 Jazzy MPPI](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/mppi_controller/configuring_mppic/)
- **RPP V2** dùng điểm nhìn trước 0,60 m, điều tiết tốc độ theo độ cong và chi phí, bật xoay căn hướng ở 0,30 rad/s và giữ pha căn góc sau khi vào vùng XY. Cách điều khiển này phù hợp với CPU thấp, jerk thấp và tỷ lệ hoàn thành quan sát cao. Pha căn hướng đóng góp thời gian xoay tại chỗ. Trong dữ liệu này, giới hạn XY 5 cm loại nhiều lượt RPP hơn giới hạn yaw 0,08 rad, dù RPP có sai số yaw trung bình cao nhất. [Nav2 Jazzy RPP](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/configuring_regulated_pp/)

Khi viết kết luận, phân biệt khả năng hoàn thành và độ chính xác. RPP V2 hoàn thành nhiều tuyến nhất trong mẫu. MPPI đạt ngưỡng chặt nhiều nhất và điều hướng nhanh nhất trên các tuyến cả ba cùng hoàn thành. DWB V3C-E bám đường sát hơn RPP trong cả ba nhóm, với chi phí jerk và thời gian xoay cao hơn MPPI. So sánh tỷ lệ hoàn thành có ít lượt lỗi và một lượt cho mỗi controller trên mỗi tuyến. Kết quả áp dụng cho các cấu hình, kịch bản Gazebo, cảm biến và điều kiện máy đã dùng. CPU và số cảnh báo trễ chu kỳ chịu ảnh hưởng tải máy, đặc biệt khi đánh giá triển khai thực.

[Thống kê môi trường](environment_metrics.csv) · [Kết quả đạt theo môi trường](environment_outcomes.csv) · [Chênh lệch ghép cặp và khoảng tin cậy](environment_paired.csv) · [Biểu đồ PDF](environment_comparison.pdf) · [Báo cáo benchmark 840 lượt](../REPORT.md)
