# B38–B39: phân tích độ trễ dừng khẩn cấp

## Bằng chứng cũ được giữ nguyên

Lượt `ppo_nav1` của B1b vẫn là **FAIL**; xem [stdout và CSV gốc](../evidence/controlled_navigation/ppo_nav1.log) cùng [watchdog](../evidence/controlled_navigation/ppo_nav1/watchdog.log). Nhánh `bounded_navigation` trong harness cũ chỉ ghi `fault = monotonic()`, rồi đi qua cả ba nhánh fault mà không gửi bất kỳ yêu cầu dừng nào. Sau đó nó đo latency từ biến `fault` và thất bại tại giới hạn 0,85 s. Đây là lỗi điều khiển thử nghiệm, không phải bằng chứng service dừng đã chậm.

Trong log cũ, watchdog chuyển `leased` cuối tại wall 21931.732262 sang `qualification_boundary` tại 21931.752645. Arm bắt đầu wall 21929.747503: chênh 2,005142 s, khớp đúng lease 2 s. Vận tốc odometry cuối vượt ngưỡng dừng ở wall 21931.749699. Status `emergency_stop` chỉ xuất hiện tại wall 21932.702057, **sau** boundary 0,949412 s; đó là abort dự phòng, không phải cơ chế dừng ban đầu. Tọa độ cuối x≈0,015007 m, yaw≈−0,034564 rad; wheel targets zero. Lượt cũ không lưu thời điểm trigger trước assertion, vì vậy không thể khôi phục latency trigger→dừng chính xác. Không sửa, xóa hay đổi nhãn FAIL của lượt này.

## Đồng hồ và quan hệ nhân quả

Trên cùng phiên WSL/Linux, Python `time.monotonic()` và C++ `std::chrono::steady_clock` cho cùng miền CLOCK_MONOTONIC. Preflight không chuyển động ghi event ID `preflight-466`: trigger 662.147246747, watchdog receipt 662.147945, service acknowledgement 662.148562064 s. Quan hệ trigger ≤ receipt ≤ acknowledgement được kiểm tra bằng assertion, không suy diễn từ timestamp ROS simulation. Mọi phép so latency giữa các tiến trình dùng wall monotonic này. Simulation time được ghi riêng từ odometry và Gazebo status; nó không được trừ trực tiếp với wall time.

Event ID có trong trigger JSON, log supervisor (detected và zero published), Gazebo status (receipt monotonic), ROS accepted-command CSV và timeline. Timestamp “downstream first status sim” là lần publish status đầu tiên sau service receipt, không giả làm thời điểm receipt chính xác theo sim. Odometry và Gazebo pose là hai nguồn độc lập để xác nhận dừng. [Raw evidence mới](../evidence/stop_latency/) có manifest SHA-256.
