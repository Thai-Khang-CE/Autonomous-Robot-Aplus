# B1b — Kết quả điều hướng có kiểm soát

**NOT RUN — cổng B1a chưa đạt.** Không chạy thử chuyển động tốc độ thấp, PPO, SAC hoặc điều hướng tới goal trong Gazebo. Không có trajectory chuyển động, outcome, thời gian dừng từ trạng thái đang chạy, hay metric Gazebo để so với mô phỏng số 2D.

B1a đã dùng `baseline.sdf` để kiểm tra zero-only và giữ pose đứng yên. World có mặt sàn khai báo 12 × 10 m, chưa có tường chắn chu vi trong source. Scan lúc kiểm tra có 360/360 `+Inf`, nằm ngoài chính sách mặc định của adapter. Trước các ca chuyển động cần xác minh quy ước no-return và một biên an toàn có thể kiểm tra được. Checkpoint lịch sử không được nạp cho các ca này. [Tiêu chí còn thiếu](downstream_stop_verification.md)
