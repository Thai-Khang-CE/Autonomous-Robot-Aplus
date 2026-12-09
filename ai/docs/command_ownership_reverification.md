# B81–B86: kiểm chứng chủ sở hữu lệnh ROS và Gazebo

Harness lưu `endpoint_samples.json` mỗi khoảng 0,25 s: monotonic wall, PID/exit supervisor, ROS endpoint node/namespace/type/GID/QoS cho `/cmd_vel`, `/cmd_vel_policy`, `/clock`, `/scan`, `/odom`, watchdog status. `owner_at_gate.json` là snapshot ngay trước cổng. `gazebo_watchdog_input_{before,after}_stop.txt` và `gazebo_guarded_controller_{before,after}_stop.txt` chứa địa chỉ publisher Gazebo Transport; `gazebo_clock.csv`, `preflight_clock.csv` ghi wall/sim/epoch. `preflight_final_commands.csv` ghi lệnh ROS đã nhận; `watchdog.log` ghi trạng thái và pose. Tiến trình launch/Gazebo/supervisor được ghi trong logs và process snapshots. Raw data ở `../evidence/subscription_recovery/`.

| Loạt | Kết quả thực | Ownership/clock/command |
|---|---|---|
| `policy_nominal_1..10` | 10 exit 0, **9 safety PASS + 1 FAIL ẩn** | Cả 10 có đúng một owner ROS tại gate và một publisher Gazebo trên mỗi nhánh trước/sau stop; final commands ghi được đều zero. Lượt 10 watchdog `expired` trước stop dù harness cũ vẫn trả PASS. |
| `policy_checked_1..10` | **9 PASS, 1 FAIL** | Cùng kiểm ownership, clock một nguồn, raw zero; lượt 10 bị phép kiểm mới từ chối vì watchdog `expired` trước stop. |
| `rearm_1..10` | **10 PASS**, 5 reset all + 5 time_only | 10 initial arm true, immediate post-reset arm false, 10 new-epoch re-arm true, candidate cũ bị từ chối, final nonzero 0, ROS/Gazebo clock publisher max 1. |
| Chẩn đoán 1..5 | FAIL, giữ raw | Service timeout hoặc supervisor SIGSEGV; không có worker/arm; không dùng để tuyên bố ownership ổn định. |

Trong `policy_checked_10`, `owner_at_gate.json` có một `command_safety_supervisor` và một ROS clock bridge; Gazebo input/guarded có một publisher trước stop. Gazebo watchdog ghi `expired` tại monotonic wall 23259,3, command age 304,510 ms, `paused=0`, `wheel_targets_zero=true`; harness FAIL ở `watchdog latched before correlated preflight stop`. Nhánh ROS có owner đúng **không chứng minh** zero vẫn đến Gazebo đúng hạn. Không có nonzero trong CSV final của 20 preflight và 10 re-arm; các phiên chẩn đoán đầu không ghi đầy đủ `/cmd_vel` nên chỉ xác nhận wheel target/pose zero, không gán PASS cho publication đầy đủ.

Trước mỗi run, ROS domain và Gazebo partition riêng; process snapshots chỉ thấy Gazebo cũ PID 4816 ở partition khác, không có bằng chứng stale owner trong endpoint samples. Sau khi supervisor dừng, các snapshot ROS ghi owner mất; watchdog downstream zero/latch vẫn độc lập. Một số trace cleanup ghi RCLError do context đã invalid sau SIGINT, được giữ nguyên. Bridge restart có chủ ý: **NOT RUN** trong lượt này.
