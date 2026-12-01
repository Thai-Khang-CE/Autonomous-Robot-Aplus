# B56: quyết định cổng pre-arm

**Phục hồi clock được xác nhận ở mức no-motion; chưa cho phép SAC chuyển động.** Một nguồn clock duy nhất và dữ liệu mới là điều kiện trước worker/arm. Clock Gazebo/ROS lùi hoặc reset downstream phải xóa epoch cũ, disarm và làm candidate zero. Ngưỡng dừng gốc **0,85 s** không thay đổi.

| Hạng mục | Kết quả |
|---|---|
| B51 bảo toàn Git và FAIL gốc | PASS: giữ .gitattributes, báo cáo B45–B50, SAC pre-arm FAIL và raw evidence; không ghi đè checkpoint |
| B52 clock bridge, thứ tự launch, nguồn clock | PASS cho fixture: trùng nguồn tái hiện lùi; reset Gazebo có thể không thấy trên ROS clock; PID lịch sử chưa xác định |
| B53 trace trước worker | PASS: wall monotonic, ROS/GZ sim, publisher topology, sự kiện launch/reset/dừng launch |
| B54 tái hiện không lệnh khác 0 | PASS: duplicate làm clock lùi, không có /cmd_vel owner |
| B55 sửa gốc và test | PASS cho unit và no-motion: chờ topology, Gazebo clock trực tiếp, invalidate epoch, 145 pytest, build 2 gói |
| B56 arm sau reset với supervisor thật | NOT RUN: chưa yêu cầu arm sau world reset trong tiến trình live; chưa thể tuyên bố gate motion an toàn đầy đủ |

Rủi ro còn lại: chưa quan sát arm từ chối sau reset trong supervisor thật, chưa kiểm tra worker thật với checkpoint SAC sau phục hồi. WorldControl Python request timeout dù clock cho thấy reset, cần kiểm tra phản hồi service trong thử nghiệm tiếp. Không chạy PPO/SAC closed-loop, không chuyển động, training, hardware, benchmark, push, merge hoặc đổi main/Overleaf. Bước motion tiếp theo cần đánh giá lại gate và phê duyệt riêng.
