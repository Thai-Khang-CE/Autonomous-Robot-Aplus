# Quá trình hiệu chỉnh DWB, MPPI và RPP trong mô phỏng điều hướng trong nhà

**Ngày tổng hợp 14/12/2026 · ROS 2 Jazzy · Gazebo Harmonic · Robot vi sai Aplus**

Mục tiêu là tăng tỷ lệ hoàn thành tuyến, sau đó xem xét độ chính xác đích, dao động, thời gian và độ mượt. Các giá trị được chọn theo kết quả của những phương án đã thử. Khi nhiều biến thay đổi cùng lúc, số liệu chỉ cho phép đánh giá **cả bộ cấu hình**. Những giải thích cơ chế dưới đây được phân biệt với quan sát trực tiếp.

| Mốc | Quyết định | Bằng chứng chính |
|---|---|---|
| V1 | Chuẩn hóa điều kiện dừng, chỉnh AMCL và pha tiếp cận đích của ba controller | Pilot 27/27. Benchmark riêng 235/252, không ghi nhận va chạm |
| V2 | DWB giữ chiều xoay lâu hơn. RPP xoay nhanh hơn và giữ pha căn góc. MPPI giữ V1 | Đợt so sánh dừng ở 134/168 lượt. Có 67 cặp cho từng controller được chỉnh |
| V3A/B → V3C | DWB chuyển sang lấy mẫu trong cửa sổ vận tốc, sau đó mở rộng cửa sổ và khôi phục ngưỡng tốc độ | V3A và B đều 0/3. V3C đạt 3/3 trên cùng tập nhỏ và 49/50 trong đợt mở rộng |
| V3C-E | DWB ưu tiên hướng bám đường ở đoạn cua khó | Tuyến lỗi từ 0/3 lên 3/3. Năm tuyến bổ sung đều đạt, nhưng chuyển động giật hơn |

**Trạng thái khi viết báo cáo.** Cấu hình trong [thư mục controller](src/robot_aplus_navigation/config/controllers/) là DWB V2, RPP V2 và MPPI V1. V3C-E là ứng viên thử nghiệm riêng. Các số liệu bên dưới chỉ mô tả mô phỏng.

## 1. Điều kiện thí nghiệm và cách đọc số liệu

NavFn A* tạo đường toàn cục. Action `FollowPath` giao đường đã lưu cho controller tạo lệnh vận tốc theo trạng thái hiện tại. Giữ chung đường A*, điểm đầu, đích và seed Gazebo trong từng cặp so sánh giúp hạn chế ảnh hưởng của planner. Các đợt benchmark dùng AMCL, không lập lại đường hay gọi recovery. Cùng seed vẫn có thể khác lịch thực thi và trạng thái bộ lọc.

- **Đạt benchmark** khi action thành công đúng hạn, không va chạm, robot dừng ổn định và sai số pose Gazebo sau dừng ≤ 0,15 m và ≤ 0,15 rad. Thời hạn trong các đợt chính tính bằng giây mô phỏng theo `max(30, 12 × L + 10)`, với L là chiều dài đường tính bằng mét.
- **Đạt ngưỡng chặt** khi lượt đạt còn thỏa đồng thời XY ≤ 0,05 m và |yaw| ≤ 0,08 rad trên Gazebo. Nav2 kiểm tra pose định vị trong lúc điều khiển. Robot có thể tiếp tục dịch chuyển hoặc xoay khi giảm tốc sau khi action kết thúc.
- **Sai số XY** là khoảng cách Euclid đến đích. **RMSE bám đường** là căn trung bình bình phương khoảng cách ngắn nhất từ các vị trí robot tới đường tham chiếu. **Jerk RMS** đo mức thay đổi gia tốc tuyến tính, đơn vị m/s³. Giá trị lớn hơn thường biểu thị chuyển động kém mượt hơn.
- Tỷ lệ đạt tính cả lượt thất bại. So sánh thời gian hoàn thành giữa hai phiên bản chỉ dùng các cặp cùng đạt. Trên tuyến hết giờ, khoảng cách còn lại mô tả vị trí khi kết thúc thử nghiệm. Không tính phần trăm nhanh hơn từ thời hạn đó.

## 2. Điều kiện dừng và định vị dùng chung

### 2.1. Vì sao giảm dung sai và giữ SimpleGoalChecker?

Ban đầu `general_goal_checker` cho phép 0,25 m và 0,25 rad. Dung sai này rộng hơn yêu cầu đo sau dừng. Ngay cả khi thử 0,15 m và 0,15 rad, một lượt DWB còn cách đích 15,53 cm và một lượt MPPI còn 19,53 cm. Nhóm thử lần lượt 0,10 m / 0,12 rad, 0,08 m / 0,10 rad rồi 0,05 m / 0,08 rad để dự phòng sai số định vị và chuyển động còn lại. DWB đồng bộ `xy_goal_tolerance` với checker để tránh chuyển sang xoay cuối quá sớm.

Trên bốn tuyến cùng bản đồ 5 cm, giảm dung sai từ 0,10 m / 0,12 rad xuống 0,08 m / 0,10 rad đưa sai số XY trung bình từ 8,82 xuống 6,82 cm. Cả hai đạt 4/4. Ở ngưỡng cuối 0,05 m / 0,08 rad, thử ba checker trên ba tuyến × ba controller cho mỗi phương án.

| Checker | Đạt | Đạt chặt | XY (cm) | Góc (°) | Thời gian (s) |
|---|---:|---:|---:|---:|---:|
| A · SimpleGoalChecker, stateful bật | 9/9 | 4/9 | 4,56 | 2,97 | 19,15 |
| B · SimpleGoalChecker, stateful tắt | 9/9 | 2/9 | 4,99 | 2,36 | 19,16 |
| C · StoppedGoalChecker, stateful tắt | 9/9 | 2/9 | 4,91 | 4,00 | 21,50 |

A ghi nhận điều kiện XY đã đạt khi chuyển sang kiểm tra góc. B kiểm tra lại XY mỗi chu kỳ. C yêu cầu thêm tốc độ dưới các ngưỡng 0,02 m/s và 0,05 rad/s. Chọn **A** vì nhiều lượt đạt chặt nhất và XY trung bình thấp nhất. B có lợi thế về góc. Mẫu nhỏ và tải tính toán khác nhau nên chưa đủ cơ sở viết checker riêng. Cờ `stateful` trong plugin RPP ở mục 5 độc lập với cờ của checker.

### 2.2. AMCL ảnh hưởng ra sao đến sai số đích?

| Tham số | Trước → lựa chọn V1 | Cơ sở lựa chọn |
|---|---|---|
| `alpha1` đến `alpha4` | 0,2 → 0,01 | Giảm nhiễu mô hình chuyển động khi odometry mô phỏng có độ lặp lại cao. Cần ước lượng lại với trượt bánh và encoder thật |
| `laser_max_range`, `max_beams` | 100 → 10 m, 60 → 72 tia | Khớp tầm LiDAR mô phỏng và lấy thêm quan sát hình học. Chưa tách riêng ảnh hưởng của 72 tia |
| `sigma_hit` | 0,20 → 0,12 m | Thu hẹp vùng phù hợp của phép đo. Thử 0,065 m trên lưới 2,5 cm làm RMSE XY tăng từ 1,75 lên 1,91 cm nên giữ 0,12 m |
| `update_min_d`, `update_min_a` | 0,25 m / 0,20 rad → 0,08 / 0,10 → 0,04 / 0,06 | Cho phép cập nhật với chuyển động nhỏ hơn dung sai đích, nhất là lúc căn góc |
| Độ phân giải bản đồ benchmark | 0,10 → 0,05 → 0,025 m/ô | Giảm sai lệch khi biểu diễn biên tường. Đây là bản đồ đầu vào dùng chung cho Nav2, không phải tham số riêng của AMCL |

Trên bốn tuyến DWB, riêng thay bản đồ 10 cm bằng 5 cm giảm RMSE vị trí AMCL từ 6,07 xuống 3,16 cm. Trong **đợt riêng** trên ba tuyến RPP, lưới 5 → 2,5 cm giảm RMSE AMCL từ 3,01 xuống 1,75 cm, nhưng góc cuối chỉ đổi từ 6,39° xuống 6,35°. Vì vậy cần kiểm tra thêm quá trình hãm xoay của RPP. Không ghép hai đợt thành một chuỗi đo duy nhất.

Nguồn đối chiếu gồm [thử ban đầu](log/local-opt-20261213/decisions.md), [tinh chỉnh DWB và AMCL](log/dwb-amcl-20261213/REPORT.md), [đối chứng bản đồ](log/dwb-amcl-refine-20261213/REPORT.md), [thử A/B/C](log/goal-abc-20261213/REPORT.md) và [thử AMCL cùng RPP](log/amcl-rpp-20261213/REPORT.md).

## 3. DWB từ cấu hình ban đầu đến V2

### 3.1. V1 giải quyết lùi trong hành lang, lấy mẫu và chuyển pha

DWB tạo các quỹ đạo ứng viên, loại ứng viên không hợp lệ và chọn quỹ đạo hợp lệ có tổng chi phí thấp nhất. Mỗi critic đánh giá một đặc tính. Trọng số lớn chỉ tác động đến thứ hạng nếu điểm thành phần khác nhau giữa các ứng viên. Bảng dưới đối chiếu cấu hình trước và sau commit `50168a5`.

| Tham số | Ban đầu → V1 | Vấn đề và lý do thay đổi |
|---|---|---|
| `min_vel_x` | −0,25 → 0 m/s | Từng lùi rồi kẹt ở đầu hành lang. Cho DWB xoay để hướng vào đường trước khi tiến. Đổi lại, FollowPath mất lựa chọn lùi. BackUp riêng vẫn giữ nguyên |
| `min_speed_xy`, `min_speed_theta` | 0 → 0,02 m/s, 0 → 0,14 rad/s | Hạn chế mẫu gần đứng yên khi cần chuyển hướng. Đây là điều kiện lọc mẫu phối hợp, không ép mọi lệnh phải đồng thời vượt cả hai ngưỡng |
| `vx_samples`, `vtheta_samples` | 20 × 31 → 12 × 23 | Giảm lưới danh nghĩa từ 620 xuống 276 tổ hợp khi vy chỉ có một mẫu. Số mẫu góc lẻ giữ tính đối xứng. Thử nhóm 15 × 27 với ngưỡng và bước góc khác cho XY 7,46 cm so với 6,82 cm của nhóm 12 × 23 |
| `sim_time` | 1,0 → 1,4 s | Ở 0,25 m/s, đoạn dự phóng danh nghĩa tăng từ 0,25 lên 0,35 m để nhìn xa hơn khi vào cua. Thử 2,4 s ở tuyến quay đầu sau này cho RMSE 12,79 cm |
| `xy_goal_tolerance`, `trans_stopped_velocity` | 0,25 → 0,05 m, 0,03 → 0,02 m/s | Đồng bộ vùng chuyển sang RotateToGoal và yêu cầu tốc độ tịnh tiến nhỏ hơn khi bắt đầu pha đứng xoay |
| `ObstacleFootprint.scale` | Chưa bật → 0,01 | Bổ sung kiểm tra đa giác thân xe khi quay sát góc, giữ `BaseObstacle.scale = 0,02` để tính chi phí tại tâm |
| `PathAlign.scale`, `forward_point_distance` | 64 → 32, 0,10 → 0,25 m | Giảm việc bám quá chặt đoạn cục bộ, dùng điểm phía trước xa hơn để phân biệt hướng qua cua |
| `GoalAlign.scale`, `forward_point_distance` | 0 → 14, 0,10 → 0,325 m | Bổ sung thông tin hướng về mục tiêu cục bộ khi bám đường. RotateToGoal xử lý yaw cuối |
| `PathDist.scale`, `GoalDist.scale` | 64 → 40, 24 → 28 | Cho phép lệch đường vừa phải để tạo tiến độ qua góc cua |

Bộ cũ với hai trọng số bám đường 64 và GoalAlign bằng 0 từng kẹt ở lối hẹp. Bộ cân bằng 32/32 và GoalAlign 16 qua được lối hẹp nhưng gặp đường đi lùi 0,11 m ở đầu tuyến open. Vì vậy các thử nghiệm sau thay cả khoảng chiếu và trọng số. Bộ trung gian 12 × 23 đạt 7/7 lượt trên sáu tuyến nhưng còn sai số cuối trung bình 9,60 cm, dẫn tới các thử nghiệm dung sai và AMCL ở mục 2. Không có phép đo chứng minh từng trọng số V1 là tối ưu riêng lẻ.

### 3.2. V2 xử lý đổi chiều xoay liên tục

Khi đường ở sau lưng, DWB từng đảo chiều năm lần trong 10,07 s rồi trả mã 105. `PoseProgressChecker` yêu cầu dịch chuyển 0,15 m hoặc xoay 0,30 rad trong 10 s. Với `Oscillation.oscillation_reset_angle` mặc định 0,20 rad, bộ nhớ hạn chế đảo chiều có thể được xóa trước khi đạt tiến độ góc. Đây là cơ chế có thể duy trì dao động, chưa xác định được nguyên nhân của lần đảo chiều đầu tiên.

| Ngưỡng đặt lại (rad) | Đạt trên tập phát triển | Tổng thời gian dao động nhỏ (s) | Đảo chiều trung bình trên 12 cặp cùng đạt |
|---:|---:|---:|---:|
| 0,2 | 13/15 | 41,5 | 7,75 |
| 0,5 | 15/15 | 35,5 | 7,83 |
| **0,8** | **14/15** | **0** | **6,75** |
| 1,7 | 15/15 | 0 | 7,25 |

Chọn **0,8 rad** vì có ít lần đảo chiều nhất và xoay ngắn hơn 1,7 rad trên các cặp cùng đạt. Lượt thất bại do TF trước khi robot di chuyển vẫn tính vào mẫu số. Khi thêm ba tuyến kiểm tra, V1 đạt 15/18 và V2 đạt 17/18. Kết quả trên tập lớn hơn ở mục 6 cho thấy dao động biên độ lớn vẫn tồn tại.

## 4. MPPI ưu tiên vị trí trước khi căn góc cuối

MPPI đánh giá nhiều chuỗi lệnh dự đoán. Cấu hình giữ `DiffDrive`, 2.000 mẫu, 56 bước × 0,05 s = 2,8 s. Mục tiêu hiệu chỉnh là tránh vừa cố căn yaw cuối vừa phải đi hết đoạn còn lại. Trong thử nghiệm ban đầu, biến thể bắt đầu ưu tiên góc ở 0,35 m không đạt trên tuyến hẹp.

| Tham số | Trước → V1 | Lý do |
|---|---|---|
| `GoalCritic.cost_weight` | 5 → 12 | Tăng ưu tiên giảm khoảng cách tới đích trong đoạn cuối |
| `GoalCritic.threshold_to_consider` và `PathFollowCritic.threshold_to_consider` | Cùng 0,8 → 0,6 m | Dùng chung mốc chuyển ưu tiên từ tiến dọc đường sang tiếp cận vị trí đích |
| `GoalAngleCritic.cost_weight`, `threshold_to_consider` | 3 → 2, 0,50 → 0,18 m | Giảm ảnh hưởng của yaw cuối từ xa. Trong vùng khoảng 0,18–0,60 m, ưu tiên giảm sai số vị trí trước |
| `PathAlignCritic.threshold_to_consider` | 0,50 → 0,25 m | Duy trì bám đường gần đích hơn trước khi nhường ưu tiên cho tiếp cận cuối |
| `CostCritic.near_goal_distance` | 1,0 → 0,5 m | Thu hẹp vùng giảm ảnh hưởng chi phí gần đích. Vẫn dùng kiểm tra footprint và chi phí va chạm |

**Vì sao giữ giới hạn gia tốc dự đoán?** Thử đặt `ax_max / ax_min / az_max` theo bộ làm mượt ở +0,25 / −0,45 m/s² và 0,8 rad/s² cho lỗi 105. Bộ +0,50 / −0,60 và 1,2 hoàn thành đường qua cửa nhưng lệch 29,19 cm. Vì vậy giữ giới hạn dự đoán +1,5 / −1,5 và 2,5, còn bộ làm mượt áp dụng giới hạn lệnh đầu ra cũ. Sai khác giữa dự đoán và thực thi là hạn chế cần ghi nhận.

**Vì sao XY của MPPI thường nhỏ hơn?** MPPI vẫn tính chi phí khoảng cách trên chuỗi dự đoán khi gần đích. DWB và RPP có pha chuyển rõ hơn sang xoay khi đã vào vùng XY. Do đó hai controller này có thể dừng tịnh tiến gần biên dung sai, còn MPPI có thể tiến sâu hơn trước khi dừng. Ngoài ra còn có sai số AMCL và chuyển động sau lệnh dừng. Đây là cách giải thích phù hợp với dữ liệu V1, chưa cô lập tác động riêng của mỗi critic. MPPI không được chỉnh thêm ở V2 và V3.

## 5. RPP cân bằng sai số góc và thời gian xoay

RPP chọn điểm nhìn trước trên đường để điều khiển độ cong. Khi cần xoay tại chỗ, tốc độ xoay và khả năng giảm tốc quyết định phần góc robot còn đi thêm sau khi bắt đầu hãm.

| Giai đoạn | Thiết lập | Cơ sở lựa chọn |
|---|---|---|
| Khảo sát nhìn trước | Giữ `lookahead_dist = 0,60 m` cố định, `desired_linear_vel = 0,25 m/s` | Nhìn trước tối thiểu 0,25 m từng gây xoay qua lại ở đầu tuyến. Trên bài cua, cố định 0,60 m cho XY 12,65 cm so với 15,18 cm của phương án theo vận tốc |
| Ban đầu → V1 | `rotate_to_heading_angular_vel` 0,70 → thử 0,45 → 0,22 rad/s. Đặt `stateful = false` để kiểm tra lại XY khi xoay | Trên lưới 2,5 cm, khi giảm 0,45 xuống 0,22, góc quay thêm giảm 6,84° → 2,04°, sai số yaw giảm 6,35° → 0,96°. Thời gian tăng 20,87 → 25,33 s |
| V1 → V2 | 0,22 → **0,30 rad/s**, `stateful` false → **true**, giữ `max_angular_accel = 0,8 rad/s²` | Rút ngắn xoay đầu và cuối. Giữ pha căn góc sau khi đã vào vùng XY để hạn chế quay lại bám đường khi pose dao động |

**Cơ sở động học.** Với giảm tốc góc đều, góc hãm lý tưởng là `Δθ = ω² / (2α)`. Ở α = 0,8 rad/s², tốc độ 0,22, 0,30 và 0,45 rad/s cho góc hãm khoảng 0,030, 0,056 và 0,127 rad. Đây là ước lượng chưa kể trễ và không bằng sai số cuối đo được. Mặt khác, nếu phải quay tổng cộng 2π, riêng thời gian quay đều ở 0,22 rad/s đã khoảng 28,6 s trong khi tuyến ngắn có hạn 30 s.

**Vì sao chọn 0,30 thay cho 0,32?** Khi bật giữ pha căn góc, cả hai đạt 6/6 lượt khó. Trên năm lượt chung của ba phương án đối chứng, 0,30 chậm hơn 0,68 s nhưng sai số góc giảm từ 3,25° xuống 2,40°. Trên tập phát triển mở rộng, V1 đạt 11/16, V2 đạt 16/16. Trên 11 cặp cùng đạt, thời gian xoay giảm 16,24 → 9,34 s nhưng yaw tăng 0,81° → 2,38°. Dữ liệu quỹ đạo phù hợp với giả thuyết chuyển pha qua lại ở V1, chưa ghi trực tiếp trạng thái nội bộ từng chu kỳ.

Nguồn cho lựa chọn V2 của DWB và RPP là [thử nghiệm quay đầu trên tập phát triển](log/dev-turns-20261213/REPORT.md).

## 6. Kết quả kiểm chứng V1 và V2

### 6.1. V1 trên 28 world

[Pilot](log/pilot-27-20261213/REPORT.md) đạt 27/27 trên 9 tuyến. [Đợt chính thức V1](Evaluation_LPC_252/REPORT.md) dùng riêng 84 tuyến × 3 controller. Các trung bình tính trên lượt đạt của từng thuật toán nên mẫu số khác nhau.

| Controller | Đạt | Kẹt / hết giờ | Đạt chặt | XY (cm) | Yaw (°) | RMSE đường (cm) |
|---|---:|---:|---:|---:|---:|---:|
| DWB | 73/84 | 10 / 1 | 31/84 | 5,18 | 1,08 | 4,88 |
| MPPI | 83/84 | 1 / 0 | 79/84 | 2,50 | 1,26 | 2,75 |
| RPP | 79/84 | 0 / 5 | 40/84 | 4,81 | 1,01 | 4,02 |

MPPI dẫn đầu về tỷ lệ đạt, XY và bám đường trong V1. RPP có góc cuối trung bình thấp nhất. DWB thường kẹt, trong khi cả năm thất bại của RPP đều hết giờ. Hai dạng lỗi dẫn tới hai hướng hiệu chỉnh V2 khác nhau.

### 6.2. V2 trên phần đã chạy

[Thống kê ghép cặp 134 lượt](Evaluation_LPC_V2/partial-stats.log) bao gồm 28 tuyến số 01, 28 tuyến số 02 và 11 tuyến số 08 cho mỗi controller. Dùng V1 trên chính 67 tuyến đó. Không ngoại suy thành kết quả 84 tuyến.

| Chỉ số | DWB V1 → V2 | RPP V1 → V2 |
|---|---:|---:|
| Đạt | 57/67 → 60/67 | 62/67 → 67/67 |
| Đạt chặt | 24/67 → 23/67 | 32/67 → 27/67 |
| Số cặp cùng đạt dùng cho các hàng sau | 55 | 62 |
| Thời gian (s) | 22,65 → 22,41 | 34,62 → 30,35 |
| Xoay tại chỗ (s) | 5,38 → 5,24 | 12,46 → 8,56 |
| XY (cm) | 5,21 → 5,27 | 4,73 → 5,09 |
| Yaw (°) | 0,94 → 1,04 | 1,00 → 2,69 |

Riêng DWB, 5 lượt kẹt chuyển thành đạt nhưng 2 lượt từng đạt lại hết giờ. Trên toàn bộ 67 cặp, thời gian dao động nhỏ trung bình giảm 3,11 → 1,49 s trong khi dao động rộng tăng 1,96 → 7,60 s. V2 giảm một dạng dao động nhưng vẫn có trường hợp xoay qua lại kéo dài. RPP giải quyết cả 5 timeout, đổi lại độ chính xác cuối giảm.

## 7. DWB V3 và nguyên nhân cửa sổ vận tốc hẹp gây kẹt

V1 và V2 dùng bộ sinh mặc định của DWB. Từ V3, đặt `trajectory_generator_name = dwb_plugins::LimitedAccelGenerator` để giới hạn vận tốc ứng viên quanh vận tốc hiện tại theo gia tốc. `sim_period` xác định độ rộng cửa sổ, còn `sim_time = 1,4 s` xác định thời gian dự phóng quỹ đạo. Tần số điều khiển vẫn là 20 Hz.

| Phiên bản | Cửa sổ (s) | Ngưỡng XY (m/s) / góc (rad/s) | Reset góc (rad) | Đạt trên ba tuyến |
|---|---:|---:|---:|---:|
| V1 | Bộ sinh mặc định | 0,02 / 0,14 | 0,2 | 2/3 |
| V2 | Bộ sinh mặc định | 0,02 / 0,14 | 0,8 | 3/3 |
| V3A | 0,05 | 0,005 / 0,02 | 0,2 | 0/3 |
| V3B | 0,05 | 0,005 / 0,02 | 0,8 | 0/3 |
| V3C | 0,35 | 0,02 / 0,14 | 0,8 | 3/3 |

**Từ gia tốc đến lệnh nhỏ.** Ở trạng thái nghỉ, với 0,25 m/s² và 0,8 rad/s², một chu kỳ 0,05 s chỉ cho phép 0,0125 m/s và 0,04 rad/s. Vì vậy A/B hạ ngưỡng tốc độ. Ngay cả ở tốc độ tịnh tiến cực đại của cửa sổ đầu, dự phóng 1,4 s chỉ dài 1,75 cm. Nhiều quỹ đạo gần nhau nhận cùng chi phí trên lưới.

**Bằng chứng từ điểm critic.** Trên tuyến open đảo chiều, khung đầu V3B có 228 quỹ đạo hợp lệ nhưng chỉ 5 mức tổng chi phí. Sáu lệnh xoay dương từ 0,0218 đến 0,0400 rad/s cùng đạt điểm tốt nhất 42,75. Quy tắc chỉ thay ứng viên khi điểm thấp hơn giữ lệnh đầu trong nhóm đồng điểm.

| Critic | Điểm đã nhân trọng số của lệnh chọn ở khung đầu | Số mẫu phân biệt được ứng viên hợp lệ trong 21 mẫu V3B |
|---|---:|---:|
| GoalAlign | 16,45 | 15 |
| PathAlign | 3,20 | 21 |
| PathDist | 0 | 1 |
| GoalDist | 23,10 | 1 |
| RotateToGoal, Oscillation, BaseObstacle, ObstacleFootprint | Mỗi critic 0 | Mỗi critic 0 |

GoalDist đóng góp nhiều điểm nhất ở khung đầu nhưng hiếm khi phân biệt được các lựa chọn. Điểm 0 trên ứng viên hợp lệ cũng không loại trừ vai trò bác bỏ quỹ đạo của critic. Nếu giữ 0,0218 rad/s trong 10 s, robot chỉ quay 0,218 rad, dưới ngưỡng 0,30 rad khi không tịnh tiến. Đây là ví dụ giải thích mã 105, không phải tích phân vận tốc đo được.

**Cơ sở chọn V3C.** Tăng cửa sổ lên 0,35 s cho biên từ nghỉ 0,0875 m/s và 0,28 rad/s, tương ứng đoạn dự phóng tối đa 12,25 cm. Chỉ mở cửa sổ, giữ ngưỡng thấp, vẫn kẹt sau 10,03 s trong thử nghiệm riêng. Khi khôi phục ngưỡng V2, khung đầu có 45 mức điểm, DWB chọn 0,2291 rad/s, bộ làm mượt phát 0,04 rad/s. Cấu hình này cho phép phân biệt nhiều quỹ đạo hơn và hạn chế lệnh rất nhỏ. Chưa xác định 0,35 s là giá trị tối ưu toàn cục.

**Giới hạn khi gọi là DWA.** Cửa sổ V3C rộng bằng **7 chu kỳ**. Lệnh được chọn có thể vượt mức đạt được trong chu kỳ kế tiếp, dẫn tới chênh lệch giữa dự đoán và thực thi. Nên mô tả là DWB dùng Dynamic Window mở rộng. Đợt chẩn đoán bật `publish_evaluation` và tắt `short_circuit_trajectory_evaluation` để ghi điểm đầy đủ, có thể làm tăng tải tính toán.

Nguồn gồm [V3A/B](log/dwb-v3-20261214/REPORT.md), [điểm critic và thử cửa sổ](log/dwb-critics-20261214/REPORT.md) và [cấu hình V3C](log/v3c50-20261214/config/controllers/dwb.yaml).

## 8. V3C-E trên tuyến indoor_validation_01_route_06

[Đợt V3C mở rộng](log/v3c50-20261214/REPORT.md) đạt 49/50 lượt, gồm 36 tuyến khác nhau và 14 lượt lặp. Có 35/36 tuyến đạt lần đầu. Tuyến indoor_validation_01_route_06 hết giờ cả ở lượt đầu và hai seed chẩn đoán bổ sung. Hai lượt này nằm ngoài mẫu 50. Tuyến dài khoảng 10,10 m, có đoạn phải đi vòng và tạm thời ra xa đích.

### 8.1. Chọn trọng số theo kết quả sàng lọc

Đợt mới gồm **10 lượt trên tuyến lỗi và 5 lượt kiểm tra thêm**. Ba lượt V3C gốc lấy từ dữ liệu cũ. Giữ nguyên bộ sinh, AMCL, đường A*, giới hạn động học và các critic khác. Ký hiệu A–F ở đây chỉ các bộ trọng số, độc lập với A/B/C ở mục 2.

| Bộ | PathDist | PathAlign | GoalDist | Đạt | Kết quả từng lượt (s) |
|---|---:|---:|---:|---:|---|
| V3C gốc | 40 | 32 | 28 | 0/3 | Hết giờ cả ba |
| A | 32 | 24 | 36 | 0/1 | Kẹt 116,48 |
| B | 24 | 16 | 40 | 0/1 | Kẹt 42,31 |
| C | 16 | 12 | 48 | 0/1 | Kẹt 40,02 |
| D | 36 | 52 | 16 | 2/3 | 78,71 / 84,03 / hết giờ |
| **E** | **32** | **64** | **12** | **3/3** | **83,04 / 77,19 / 81,32** |
| F | 48 | 44 | 20 | 1/1 | 110,78 |

**Tại sao đảo hướng hiệu chỉnh?** A–C thử giảm ràng buộc bám đường và tăng ưu tiên tiến tới mục tiêu. Khi chấm lại 122 mẫu ở đoạn khó, số mẫu mà phương án tiến ≥ 0,03 m/s có chi phí thấp hơn phương án dưới 0,01 m/s là 0 với V3C, 65 với C và 21 với E. Tuy nhiên C cắt góc, RMSE tới 67,45 cm và bị kẹt. Chấm lại ngoại tuyến chỉ cho thấy thay đổi thứ hạng trên các trạng thái đã ghi. Quỹ đạo thực tế phải được kiểm chứng bằng chạy vòng kín.

- **PathDist 40 → 32** giảm mức phạt khi tâm robot cần lệch đường để chỉnh tư thế. Vẫn giữ chi phí bám đường lớn hơn mức 16 của C.
- **PathAlign 32 → 64** tăng ưu tiên đưa điểm chiếu phía trước 0,25 m bám theo đường A*. Critic này đánh giá vị trí điểm chiếu, qua đó khuyến khích hướng thân phù hợp với đoạn cua.
- **GoalDist 28 → 12** giảm sự cạnh tranh với hướng đi vòng khi quỹ đạo đúng chưa làm giảm ngay khoảng cách tới mục tiêu cục bộ.

Chọn **cả bộ E** vì hoàn thành cả ba seed 59446806, 59446807 và 59446808. D vẫn hết giờ một lần. F mới có một lượt đạt và chậm hơn cả ba lượt E. Thí nghiệm chưa tách riêng từng trọng số nên không thể quy lỗi cho một critic duy nhất.

### 8.2. Kết quả ghép cặp và đánh đổi

| Tuyến lỗi, trung bình ba seed | V3C gốc | V3C-E |
|---|---:|---:|
| Thời gian quan sát (s) | 131,18, hết giờ | 80,51, đạt |
| Khoảng cách còn lại (cm) | 275,68 | 5,62 |
| Sai lệch yaw khi kết thúc (°) | 98,56 | 0,45 |
| RMSE đường (cm) | 5,09 | 3,53 |
| Dao động rộng (s) | 78,17 | 0 |
| Dao động nhỏ (s) | 37,17 | 4,50 |
| Xoay tại chỗ (s) | 80,82 | 11,30 |

Hai phiên bản đi được các đoạn đường khác nhau trên tuyến lỗi. RMSE và thời gian dao động ở bảng này mô tả hành vi thực tế trong từng lượt. Không dùng chúng để suy ra mức cải thiện trên mọi tuyến.

| Năm tuyến bổ sung, mỗi tuyến một cặp | V3C gốc | V3C-E |
|---|---:|---:|
| Đạt | 5/5 | 5/5 |
| Thời gian (s) | 51,16 | 49,55 |
| RMSE đường (cm) | 3,53 | 2,95 |
| Sai số XY (cm) | 5,12 | 5,33 |
| Sai số yaw (°) | 0,87 | 1,07 |
| Xoay tại chỗ (s) | 13,43 | 9,75 |
| Jerk RMS (m/s³) | 2,855 | 3,323 |

E chỉ nhanh hơn **1/5 tuyến**. Riêng narrow_01_route_04 giảm từ 63,78 xuống 42,91 s, kéo trung bình xuống dù bốn tuyến khác chậm hơn. RMSE giảm khoảng 16,2% nhưng jerk tăng khoảng 16,4% và tăng ở cả năm tuyến. Trong tám lượt dùng E, cả tám đạt chuẩn benchmark, chỉ ba đạt chặt và có 26 cảnh báo trễ chu kỳ. Một lần khởi tạo AMCL thất bại trước khi gửi action đã được thử lại. Không ghi nhận va chạm trong 15 lượt sàng lọc và kiểm tra.

Xem [cấu hình E](log/v3c-weights-20261214/E/config/controllers/dwb.yaml), [bảng ghép cặp](log/v3c-weights-20261214/comparison.csv), [điểm chấm lại](log/v3c-weights-20261214/rescore.csv) và [đồ thị quỹ đạo](log/v3c-weights-20261214/before_after.png).

## 9. Kết luận dùng cho báo cáo

Trong benchmark chính thức V1, MPPI đạt 83/84 tuyến với sai số vị trí trung bình 2,50 cm trên các lượt đạt. DWB và RPP cho thấy hai giới hạn khác nhau. DWB dễ mất tiến độ khi đảo chiều xoay, còn RPP mất nhiều thời gian để căn hướng. Trên 67 tuyến ghép cặp, thay đổi V2 tăng số lượt đạt của cả hai controller nhưng giảm số lượt đạt đồng thời hai ngưỡng chính xác chặt. Với DWB, mở rộng cửa sổ vận tốc và thay đổi tương quan giữa bám đường và tiến về mục tiêu giúp xử lý một trường hợp hết giờ lặp lại. Kết quả này chưa đủ để xếp V3C-E cao hơn V2 trên toàn bộ tập benchmark. Trước khi thay cấu hình mặc định, cần kiểm chứng trên các tuyến chưa dùng để chọn trọng số và theo dõi đồng thời jerk, dao động rộng, sai số cuối và trễ chu kỳ.

### Ghi chú để tái kiểm tra

- Đối chiếu các thay đổi trước V1 bằng `git show 50168a5 -- src/robot_aplus_navigation/config`. Bản lưu [V1](Evaluation_LPC_252/config/controllers/) và [V2](Evaluation_LPC_V2/config/controllers/) tách biệt với các cấu hình thử trong log.
- Thời gian xoay tại chỗ dùng |v| < 0,01 m/s và |ω| > 0,05 rad/s. Dao động nhỏ dùng cửa sổ 5 s, dịch chuyển dưới 0,10 m, biên độ yaw dưới 0,65 rad nhưng tổng biến thiên góc trên 0,65 rad. Dao động rộng dùng cửa sổ 10 s, dịch chuyển dưới 0,15 m, biên độ ít nhất 0,65 rad và tổng biến thiên tuyệt đối trừ độ lớn biến thiên ròng vượt π/2. Tính hợp các cửa sổ trong từng chỉ báo. Các chỉ báo có thể chồng lấn nên không cộng lại.
- Các liên kết tương đối trỏ đến workspace tại thời điểm tổng hợp. Thư mục `log/` chứa dữ liệu cục bộ. Khi trích dẫn hoặc chuyển báo cáo sang máy khác, lưu kèm các bảng và cấu hình dùng làm bằng chứng. Không gộp pilot, tập phát triển, lượt chẩn đoán hay phần benchmark chưa hoàn tất vào 252 lượt chính thức.
