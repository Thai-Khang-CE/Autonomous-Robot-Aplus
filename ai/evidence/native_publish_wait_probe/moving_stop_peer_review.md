# Rà soát chuyển tiếp từ preflight sang thử dừng có chuyển động

Đã gửi các kết quả của cấu hình Fast DDS UDP loopback, lần SIGSEGV khi đóng Gazebo và chuỗi 10/10 strict zero-only cho cuộc chat dự án. Phản hồi là ý kiến rà soát, không phải kết quả xác minh độc lập hay quyết định cho phép chạy.

- **PASS — Preflight zero-only.** Đã xác minh readiness, quyền phát lệnh, arm với đầu ra zero, watchdog và thoát simulator trong 10/10 phiên với cấu hình đã chốt.
- **NOT RUN — Thử dừng có chuyển động trên cấu hình này.** Cần một phiên dùng lệnh thử xác định, không dùng policy. Chứng minh có chuyển động trước stop và đã dừng thực sự trong 0,85 s từ lúc gửi yêu cầu stop, bằng cả pose Gazebo và odometry. Giữ simulator chạy trong cửa sổ quan sát dừng hiện có.
- **NOT RUN — SAC/PPO trên cấu hình này.** Đánh giá kết quả dừng trước khi chuyển sang thử policy. Kiểm tra lại command ownership và endpoint matching khi worker thực tế được đưa vào.

## Phát hiện khi đối chiếu harness

`ai/scripts/qualify_gazebo_stop.py` có phép thử arc với 0,02 m/s và 0,04 rad/s, ngưỡng dừng 0,85 s, cửa sổ quan sát dừng 0,20 s mô phỏng. Harness này tự khởi động supervisor theo đường cũ và fingerprint của nó không bao gồm profile DDS loopback. `ai/scripts/verify_policy_navigation.py` có kiểm tra profile và sở hữu endpoint của bản đã xác minh. Chạy nguyên lệnh arc cũ không đủ để xác minh cấu hình mới.

Điều kiện trước phép thử: dùng đúng hash/binary/profile của fixture, xác minh DDS loopback theo process, hồ sơ data sharing riêng với SHM transport, chủ publisher GID/PID và endpoint Gazebo. Chốt giới hạn tốc độ, gia tốc, thời lượng và khoảng dịch chuyển theo envelope đã duyệt; xác minh abort ngoài tiến trình supervisor trước lần arm duy nhất. Khi chạy, ghi thời điểm yêu cầu stop, receipt, wheel targets bằng zero, giảm tốc và xác nhận đứng yên. Khi kết thúc, kiểm tra không tái chuyển động, watchdog không hết hạn và trace hoàn chỉnh sau khi Gazebo thoát.

Lần trao đổi này không chạy gazebo motion, SAC, PPO hoặc benchmark. Không thay đổi mã hay tiêu chí của chuỗi 10/10.
