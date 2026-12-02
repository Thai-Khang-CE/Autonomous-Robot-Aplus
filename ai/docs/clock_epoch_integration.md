# B57–B60: tích hợp clock epoch không chuyển động

## Kiến trúc và nguồn thời gian

Đã đọc AGENTS.md, mã supervisor/worker, Gazebo watchdog, bridge, launch, báo cáo và raw evidence B51–B56 trước khi thay đổi. Nhánh đầu lượt feat/gazebo-policy-adapter, HEAD ac19312596b63a0e2b01876a0278751267a72133, working tree sạch. Trong fixture, Gazebo /world/aplus/clock là nguồn sim-time; bridge cấu hình GZ_TO_ROS sang /clock. robot_state_publisher và bridge bật use_sim_time; worker/supervisor so stamp cảm biến bằng sim-time và dùng monotonic wall time cho watchdog, lease và candidate expiry.

Trace reset all và time_only đều ghi đúng một Gazebo world clock publisher và một ROS /clock publisher (ROS endpoint là ros_gz_bridge). Trước launch, dụng cụ kiểm tra Gazebo world clock publisher bằng 0. Không có nguồn thứ hai trong các fixture này. Trường hợp hai nguồn làm clock lùi 239 lần của B51–B56 vẫn được giữ nguyên, không ghi đè.

## Reset thật và epoch

| Trace | Reset request wall monotonic | Clock/epoch quan sát | Downstream |
|---|---:|---|---|
| trace_ready với supervisor thật | 6323.403 s | Gazebo clock về 0 tại 6323.940 s; supervisor ghi epoch 0 → 2 tại 6323.943 s | arm ban đầu PASS tại 6323.401 s, arm ngay sau reset bị từ chối tại 6323.951 s |
| reset_all_inspection | 6968.041 s | Gazebo 1.002 → 0.0 s, epoch 0 → 1; ROS subscriber không có bước lùi quan sát được | watchdog publisher 1 → 0, giữ 0 trong 34 mẫu topology sau reset |
| reset_time_inspection | 7025.530 s | Gazebo 2.049 → 0.0 s, epoch 0 → 1 | watchdog publisher 1 → 0, giữ 0 trong 41 mẫu topology sau reset |

Các event có thời điểm nhận monotonic, sim-time và epoch riêng; không trừ dấu thời gian giữa hai miền clock. Lệnh reset Python có lần trả timeout 3 s nhưng raw Gazebo world clock xác nhận reset đã xảy ra sau đó. Không dùng ACK timeout làm dấu hiệu kết quả reset.

RosPolicyInputs mở epoch mới khi Gazebo clock lùi ngay cả khi ROS /clock không hiện bước lùi; mã đã xóa scan, odometry, goal và TF buffer. Unit test B51–B56 xác nhận việc xóa và yêu cầu dữ liệu mới. Lượt này chưa kiểm chứng từng cache đó bằng introspection trong tiến trình supervisor ROS thực; supervisor log xác nhận sau reset sim=None và has_inputs=False. Candidate được xóa khi supervisor thấy epoch đổi; không có candidate khác 0 trong các fixture. Chưa chứng minh bằng DDS rằng candidate cũ có thể đến sau khi arm lại hợp lệ, vì không thể đạt trạng thái arm lại.

Bằng chứng thô: ../evidence/clock_epoch_integration/. Các phép thử không chạy robot.
