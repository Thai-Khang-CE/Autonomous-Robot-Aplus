# Phân tích ổn định mô phỏng Gazebo (B69–B74)

## Phạm vi và bằng chứng

Chỉ dùng Gazebo fixture `motion_safety_fixture.sdf`, robot động `robot_aplus`, lệnh candidate và final bằng zero. Mỗi lần chạy có ROS_DOMAIN_ID và GZ_PARTITION riêng. Đã giữ nguyên các thay đổi chưa commit và bằng chứng B57–B68; bản sao diff và untracked trước khi sửa nằm ngoài repo tại `/home/nvviet05/robot_aplus_ws/simulator_stability_evidence/preexisting_*`. Không đổi ngưỡng watchdog 300 ms hoặc dừng khẩn 0,85 s.

Trace mới gồm `clock.csv` (monotonic wall và sim), `world_stats.csv` (sim/real/RTF/paused/iteration), `resources.csv` (PID, start ticks, CPU, RSS, thread, scheduler wait, RAM còn, CPU PSI), `topology.json` (publisher count), `events.json`, log Gazebo/plugin/supervisor, `final_commands.csv`, model-list và kết quả reset service. Xem `../evidence/simulator_stability/`.

## Các lỗi được tái hiện và phân loại

| Trace | Quan sát trực tiếp | Kết luận |
|---|---|---|
| `profile_probe1` | C++ watchdog trong Gazebo PID 19290 ghi `simulator_stalled`, `gap_ms=567.924`, `paused=0`, `sim_ns=4521000000`; world-stats ngừng khoảng 0,611 s; RSS tăng khoảng 185→625 MiB, số thread 8→39, log đang nạp `gz-rendering-ogre2`. | Gazebo PreUpdate bị gián đoạn trong lúc robot/LiDAR renderer khởi tạo. Không phải pause có chủ ý hay chỉ chậm ROS bridge. Sự tương quan với renderer mạnh, nhưng chưa có stack trace để xác định lời gọi nội bộ chính xác. |
| `profile_probe2` | Khi tạo supervisor trước/đúng lúc renderer hoạt động, `RosPolicyInputs.snapshot()` gọi đồng bộ Gazebo `topic_info`: riêng pha `gazebo_graph_ms=1938.336` và 1940.457; snapshot tổng 2405.985/2355.680 ms. Watchdog mới `expired` sau 300.148 ms thiếu zero. | Truy vấn topology đồng bộ chặn timer supervisor, riêng với stall PreUpdate. |
| `profile_probe3` | Chuyển truy vấn sang Python thread vẫn có `tick_gap_ms=391.047`, snapshot chỉ 0.326 ms; world stats tiếp tục tăng, watchdog `expired` sau 300.087 ms. | Thread không cách ly đủ phần Python/Gazebo binding khỏi timer; dữ liệu phù hợp với tranh chấp GIL hoặc lịch chạy thread, chưa chứng minh bằng profiler. |
| `profile_probe4` | Sau cách ly bằng process, watchdog không stall/expire; arm sớm bị từ chối vì cache topology chưa có publisher count. | Discovery cần thời gian; từ chối arm là fail closed. Fixture chờ và thử lại có giới hạn, không giảm tiêu chuẩn clock. |
| `nominal_all_2` cũ | Reset đã hủy watchdog và guarded topic, robot mất khỏi model-list, nhưng endpoint Gazebo odometry vẫn còn trong discovery; phép thử đòi odom publisher biến mất nên timeout. | FAIL của phép thử lifecycle quá chặt với endpoint odometry còn tồn tại; vẫn giữ raw FAIL. Bài thử sửa lại xác nhận watchdog/guarded topic mất và model-list không còn robot. |

Trong các trace `simulator_stalled`, `paused=0` và không có sự kiện pause/resume. C++ báo ngay trong Gazebo, nên trễ bridge ROS không thể giải thích riêng sự cố PreUpdate. Sau khi renderer khởi tạo, world stats có thể tiếp tục khi supervisor tắc; đó là sự cố luồng supervisor, không phải Gazebo server dừng. Dữ liệu CPU/RAM/PSI không cho thấy cạn tài nguyên hệ thống; phần rendering chạy trên llvmpipe và tải ngắn hạn vẫn có thể gây gián đoạn. Các reset chạy trong một PID Gazebo mỗi fixture; reset xóa plugin của robot động và quy trình respawn tạo plugin mới.

## Sửa tối thiểu

1. Fixture chỉ khởi động supervisor **sau** khi robot, scan/odom và world stats đã ổn định. Trong lúc renderer khởi tạo chưa có owner `/cmd_vel`, watchdog ở `awaiting_command`, robot không được arm. Sau reset, fixture dừng supervisor cũ, xác nhận owner cũ mất, spawn robot/watchdog mới, chờ dữ liệu mới rồi khởi động supervisor mới và gọi arm tường minh.
2. `RosPolicyInputs` vẫn kiểm tra đúng một nguồn `/clock` ROS và Gazebo, nhưng thực hiện `topic_info` trong tiến trình thăm dò riêng. Vòng timer chỉ đọc cache có timestamp monotonic; cache cũ hơn 0,4 s, lỗi parser, tiến trình chết hoặc count khác 1 đều cho `clock_publisher_count=0` và từ chối arm. Không dùng timestamp sim để tính hạn wall.
3. Log health của C++ watchdog và supervisor cho phép đối chiếu monotonic wall, sim time, PID/entity, gap và trạng thái pause. Ngưỡng C++ `timeout_` 300 ms không thay đổi.

Đây là khắc phục vòng đời/đường kiểm tra an toàn; không tuyên bố đã loại bỏ hoàn toàn khoảng ngừng khi renderer khởi tạo. `nominal_rerun_all_2` vẫn có khoảng 1,0447 s giữa hai world-stats callback lúc chưa arm, sim chỉ tăng 0,001 s. Bài zero-only đã chờ qua pha này trước khi cho phép arm. Không suy ra tính ổn định của bài motion kéo dài từ kết quả zero-only ngắn.
