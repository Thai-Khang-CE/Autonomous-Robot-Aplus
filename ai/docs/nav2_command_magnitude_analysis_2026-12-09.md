# Phân tích độ lớn lệnh Nav2 — 2026-12-09

## Kết luận

Episode validation `open-validation-00-06` phát ra lệnh Nav2 nhỏ và robot chỉ đi được khoảng 0,866 m trong cửa sổ 120 giây mô phỏng; goal còn cách 5,356 m nên episode **không thành công**. Lệnh trung bình tại giao diện Nav2 candidate là 0,007220 m/s, trong khi giới hạn cấu hình là 0,070 m/s.

Bằng chứng cho thấy độ lớn thấp đã có tại `/cmd_vel_nav_candidate`, trước supervisor; không có lệnh nào bị adapter từ chối trước watchdog timeout. Tuy nhiên, raw output ở ba giai đoạn `controller_server → velocity_smoother → collision_monitor` không được ghi riêng, nên chưa thể xác định chính xác thành phần Nav2 nào làm lệnh nhỏ. Nguyên nhân gốc **CHƯA XÁC ĐỊNH**.

Cấu hình `delivery_margin_candidate` chỉ đổi `velocity_timeout` 0,3 → 0,2 giây mô phỏng. Thay đổi này không giảm giới hạn vận tốc liên tục và hiện không có bằng chứng cho thấy nó gây ra hoặc sửa được tốc độ thấp.

## Phạm vi và trạng thái episode

Đây là phân tích hậu kiểm chỉ đọc trên raw validation run có sẵn. Không chạy mô phỏng hoặc test, không sửa source/config, và không thay đổi held-out plan/evidence.

- Scenario: `open-validation-00-06`.
- Runtime controller: `nav2_mppi_controller::MPPIController`.
- Kết quả raw: `FAIL`; episode không đạt goal.
- Watchdog terminal event: `episode_timeout`, sequence 11400, epoch 0, boot ID `52dd9e54-ea03-480f-b64d-38c797ce6fe3`, monotonic 82418.666241757 s, simulation 127.948 s.
- Kết quả JSON của verifier ghi `downstream episode timeout did not match the measured 120 s contract`. Bản phân tích này không đổi FAIL thành PASS.
- GT trajectory: sim 7.978–127.938 s; goal distance 6.161169 → 5.355502 m; path length 0.865670 m. Goal tolerance là 0.25 m nên episode không hoàn thành.
- `nav2_runtime.json` ghi map server, AMCL, controller, planner, behavior server, BT navigator, velocity smoother và collision monitor đều active.

Cửa sổ đo lệnh chính kết thúc tại watchdog event, không gồm lệnh sau timeout. Các số trung bình là **trung bình theo mẫu**, không phải trung bình có trọng số thời gian.

## Độ lớn lệnh và xử lý mẫu

| Quan sát | Số liệu |
|---|---:|
| Candidate sequences duy nhất trước terminal | 5.472 |
| Lệnh được adapter chấp nhận trước terminal | 5.472 |
| Lệnh bị adapter từ chối trước terminal | 0 |
| Dòng `deferred` vì source stamp ở tương lai | 6; cùng sequence sau đó được chấp nhận, không tính lặp trong thống kê |
| Lệnh candidate sau watchdog timeout | 28, observer ghi `accepted`; loại khỏi thống kê hiệu năng |
| Candidate linear x trước terminal | mean 0.007220 m/s; min 0.000135; max 0.009633 |
| Candidate angular z trước terminal | mean abs 0.001332 rad/s; min −0.005803; max 0.005951 |
| Mẫu candidate có linear/angular đúng 0 trước terminal | 0/5472 |
| Candidate sample window | sim 8.002–127.928 s; monotonic 82136.700874179–82418.630399522 s |
| GT path speed trong episode | 0.865670 m / 119.960 s = 0.007216 m/s |
| `/cmd_vel` trước terminal | 5.697 mẫu; 58 mẫu zero, 5.639 nonzero |
| `/cmd_vel` sau terminal | 70 mẫu; cả 70 đều zero |

Các 28 candidate sau terminal thuộc sim 127.962–128.583 s. Chúng không được gộp vào hiệu năng episode; mặc dù adapter ghi chúng là accepted, trace cuối `/cmd_vel` có 70 mẫu zero sau terminal. Điều này cho thấy downstream watchdog giữ zero ở output, nhưng candidate acceptance sau terminal là tín hiệu riêng cần giữ trong review safety.

Các dòng `deferred` là log trung gian cho cùng sequence khi đợi ROS clock xác nhận source stamp tương lai; chúng được ghép với lần phân giải sequence tương ứng. Vì vậy thống kê dùng sequence cuối cùng trước terminal, không đếm dòng `deferred` như thêm một lệnh.

## Cấu hình và phiên bản

| Thành phần | Runtime/config |
|---|---|
| MPPI linear limit | `vx_min=0.0`, `vx_max=0.07 m/s`, `vx_std=0.02` |
| MPPI angular limit | `wz_max=0.15 rad/s`, `wz_std=0.04` |
| MPPI acceleration | `ax_max=0.12 m/s²`, `az_max=0.6 rad/s²` |
| Velocity smoother | 20 Hz; OPEN_LOOP; max velocity [0.07, 0, 0.15]; max accel [0.12, 0, 0.6] |
| Collision monitor | input `cmd_vel_smoothed`; output `/cmd_vel_nav_candidate`; source timeout 1.0 s |
| Candidate timeout khác baseline | 0.3 → 0.2 simulation seconds |
| ROS 2 Jazzy Nav2 MPPI | 1.3.14 |
| ROS 2 Jazzy Nav2 RPP | 1.3.14 |
| ROS 2 Jazzy velocity smoother | 1.3.14 |

Candidate trung bình bằng khoảng 10,3% giới hạn MPPI; giá trị lớn nhất bằng khoảng 13,8%. Output ở `/cmd_vel` có trung bình theo mẫu 0.007138 m/s khi giữ cả zero samples trước terminal, và 0.007212 m/s khi chỉ xét các mẫu nonzero. Lệnh cuối có cùng bậc độ lớn với Nav2 candidate; các file không cung cấp ID để ghép từng Twist thành cặp chính xác.

## MPPI so với RPP

Runtime YAML chọn MPPI, không chọn Regulated Pure Pursuit. Vì thế, source RPP không phải lời giải thích cho run này.

RPP 1.3.14 được xem như đối chiếu kiến trúc: code của nó khởi tạo từ `desired_linear_vel` rồi có thể giới hạn theo độ cong, costmap cost và khoảng cách tới goal trước khi phát lệnh. Điều này mô tả hành vi của RPP, nhưng không chứng minh bất kỳ giới hạn nào đã tác động trong episode MPPI.

Trong cấu hình MPPI, `vx_max=0.07` chỉ đặt trần; không bảo đảm controller chọn vận tốc gần trần. Raw run không lưu controller output, smoother output hoặc chi tiết optimizer/critic score, nên chưa có bằng chứng để quy tốc độ thấp cho sampling, critic weights, costmap hay limiter cụ thể.

## Đánh giá nguyên nhân

**Đã xác nhận**

1. Đến giao diện `/cmd_vel_nav_candidate`, lệnh linear x đã có mean khoảng 0,00722 m/s.
2. Adapter không từ chối các candidate trước watchdog timeout.
3. Lệnh cuối `/cmd_vel` có trung bình theo mẫu tương tự; không thấy bằng chứng supervisor đã hạ toàn bộ lệnh từ 0.07 xuống 0.007 m/s.
4. Sau watchdog timeout, final command samples đều zero.
5. Runtime chọn MPPI; RPP không active.

**Chưa xác định**

Không có trace riêng ở raw MPPI output, smoother input/output và collision-monitor input/output. Vì vậy hiện chỉ kết luận được lệnh đã nhỏ tại candidate boundary; chưa phân biệt được MPPI optimization, velocity smoothing, collision-monitor regulation hay dữ liệu path/costmap đầu vào. Không suy ra nguyên nhân từ việc không có supervisor rejection.

## Bước kiểm tra tiếp theo trước tuning

Trên **validation split**, giữ nguyên giới hạn và ghi đồng thời các giai đoạn:

1. Raw `controller_server` output.
2. `cmd_vel_smoothed` output.
3. `/cmd_vel_nav_candidate` output của collision monitor.
4. Supervisor candidate decision và final `/cmd_vel`.
5. Nav2 global/local plan, current pose, goal vector, costmap clearance và MPPI trajectory diagnostics nếu có thể thu thập không làm thay đổi đáng kể timing.

Ghi monotonic receipt time, ROS/simulation source stamp, epoch và process identity. Không ghép Twist bằng payload zero/nonzero vì chúng không có message ID; dùng timestamps/windows và mô tả sai số ghép. Tìm stage đầu tiên mà magnitude giảm rõ rệt rồi mới thiết kế thử nghiệm điều chỉnh một tham số.

Mọi thử nghiệm thay đổi controller phải dùng validation scenarios và một benchmark freeze mới; không điều chỉnh trên held-out. Phải công bố map/localization information asymmetry khi so sánh Nav2 với PPO/SAC. Báo cáo này không chạy lại held-out, không sửa plan và không đưa ra kết luận benchmark.

## Provenance

SHA-256 của configuration, runtime snapshot và raw evidence được ghi trong derivative JSON cùng thư mục `command_magnitude_analysis.json`. Báo cáo nền là `ai/docs/nav2_delivery_margin_verification_2026-12-09.md`.
