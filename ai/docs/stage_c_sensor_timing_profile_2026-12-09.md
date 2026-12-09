# Profile thời gian cảm biến — 2026-12-09

## Lý do và phạm vi

Sau zero_native_timeout_01 FAIL scan_stale, chưa mở lại motion. Source stamp scan19.300→19.334s cách34ms sim, nhưng ROS/Gazebo observers cách352.670/373.260ms wall. Trong cùng cửa sổ, clock vẫn tiến và max gap40.719ms. Không xác định được renderer, sensor update, scheduling hay transport là nguồn trễ cụ thể; không dùng power query sau FAIL làm bằng chứng nguyên nhân. Bản FAIL và1259 publish calls zero được giữ nguyên.

Thực hiện ba phép đo disarmed riêng: cùng generated world geometry, scan30Hz, headless ogre2, bridges tách; không goal navigation, không policy/candidate publisher, không arm. Hai profile có supervisor chỉ cấp goal data để xây inputs, bật zero-only interlock; không xác nhận cutoff/arm. Resource collector tái dùng `ai/evidence/sustained_sensor_health_20261208/collect_health.py`. Chỉ diagnostic, không phải safety qualification hoặc benchmark.

| Profile | Cửa sổ đo wall | ROS/GZ scan gap max | Median native-reported RTF | Actual final publish calls |
|---|---:|---:|---:|---:|
| Robot/bridges,1ms, không supervisor |44.678s|151.724/156.364ms|0.4324|0|
| Thêm supervisor disarmed,1ms |44.626s|145.634/143.674ms|0.5007|902, đều zero|
| Supervisor disarmed,2ms candidate |44.595s|79.289/80.519ms|0.9986|938, đều zero|

Native statistics RTF là giá trị hệ thống báo từng mẫu, không dùng giá trị tức thời nhỏ nhất/lớn nhất làm bảo đảm worst-case. Các runs không randomized và chỉ n=1 mỗi profile; không suy quan hệ nhân quả từ median. Không có arm_transition hoặc authorized_decision trong hai trace supervisor.

## Ứng viên2ms

Tái dùng SDF đã có và đã installed:
`src/robot_aplus_simulation/worlds/stage_c_generated_unique_v3/open_validation_00_physics2ms_candidate.sdf`,
SHA256 `7e39d451ece6400192ac73caaec6256acf27e2af5a9c2bd7651c8aa77259785e`.
So sánh XML sau khi bỏ physics element: identical với original. Chỉ max_step_size0.001→0.002; target RTF1 giữ nguyên. Physics profile name trong XML vẫn1ms, vì vậy không dùng nhãn log đó để kết luận step size.

Bằng chứng 45s hỗ trợ thử performance candidate có dư địa sensor lớn hơn, không chứng minh đã chữa root cause lịch sử hoặc bảo đảm hoạt động full-stack. Trước motion cần full-stack zero120sim với actualguard; sau đó cần moving-stop trên dynamics2ms. Không đổi watchdog300ms, stop0.85s, sensor freshness300ms, goal/dimensions/checkpoints. Nếu chọn làm nominal phải freeze mới và áp dụng cùng mọi method; không trộn config trong benchmark.

## Dữ liệu và giới hạn overhead

Raw dưới `ai/evidence/terminal_command_drain_20261209/`:
`disarmed_resource_01/`, `disarmed_supervisor_resource_01/`, `disarmed_supervisor_physics2ms_01/`.
Mỗi thư mục có summary, analysis, native_health.jsonl, events.jsonl, cleanup và scripts sibling tái lập command.
Native collector0 dropped; CPU~2.06–2.14s trên52–55s raw wall, khoảng4% một core. Observer và logging overhead chưa có A/B tắt/bật được randomized; không gọi đây là phép đo overhead chính xác của toàn bộ tracing.

CPU Gazebo median khoảng209–221% một core, supervisor khoảng106–114%; process nhiều threads có thể vượt100%. Không suy thread blocking hoặc core saturation từ các giá trị này. /proc pressure, memory, schedstat được giữ trong raw. Các timestamps WSL dùng cùng CLOCK_MONOTONIC và boot; native collector còn ghi RAW để kiểm tra tốc độ khoảng thời gian. Không trừ Windows QPC với WSL MONOTONIC. Windows host resource snapshots chỉ là context với UTC/QPC; phạm vi overlap phải đọc theo timestamps, không suy causality microsecond.

Kết luận hiện tại: diagnostic đã thu dữ liệu thành công, **chưa giải quyết căn nguyên scan gap full-stack**. Full-stack zero120sim2ms candidate đang được kiểm định riêng. Historical304.510ms/318.592ms/rclpy vẫn UNRESOLVED.
