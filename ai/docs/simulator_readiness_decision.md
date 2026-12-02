# Quyết định cổng ổn định mô phỏng (B69–B74)

**PASS cho kiểm chứng zero-only reset/re-arm sau warm-up; chưa phê duyệt SAC motion.** Cấu hình nominal đã hoàn thành 10/10 reset all và 10/10 reset time_only trong các Gazebo process độc lập, clock một nguồn, không final nonzero, không watchdog `simulator_stalled` trong cửa sổ đã arm. Reset làm mất quyền cũ, dữ liệu/TF/goal/candidate cũ không được tái sử dụng, và supervisor thật chỉ arm lại sau watchdog và dữ liệu đồng bộ mới. Fail-closed khi clock/topology chưa sẵn sàng được quan sát trong `profile_probe4`; các FAIL trước giữ nguyên.

**Giới hạn quyết định:** Gazebo/OGRE2 trên llvmpipe vẫn có stall startup tối đa 1,0447 s trước khi có supervisor/arm; quy trình an toàn không cho phép quyền điều khiển trong pha đó. RTF median 0,797; 20 lượt zero-only ngắn không chứng minh hiệu năng điều hướng dài hay dừng robot đang chuyển động dưới mọi mức tải. Một khoảng nhận world-stats 0,3214 s trong cửa sổ chạy không được diễn giải là PreUpdate stall vì sim vẫn tiến và watchdog không ghi latch. Ngưỡng watchdog **300 ms** và ngưỡng dừng khẩn **0,85 s** giữ nguyên. Không mở cổng motion trong lượt này; chờ review và phê duyệt riêng trước khi thử SAC.

| Kiểm tra | Kết quả | Bằng chứng |
|---|---|---|
| Bảo toàn working tree và FAIL lịch sử | PASS, với giới hạn stdout nêu trong reset report | diff/tar ngoài repo, toàn bộ trace cũ; `nominal_all_1_run.log` bị ghi đè nhưng raw trace còn |
| Clock một nguồn, PID riêng, watchdog mới | PASS 20/20 | `topology.json`, `resources.csv`, lifecycle log |
| Reset mất arm/data cũ, re-arm rõ ràng, candidate cũ bị loại | PASS 20/20 | `events.json`, supervisor logs, summaries |
| Không nonzero ROS final | PASS 20/20 | `final_commands.csv`, `summary.json` |
| Không stall PreUpdate khi đã arm trong nominal runs | PASS 20/20 | C++ `watchdog_health` logs, `analysis_metrics.json` |
| Startup hoàn toàn không stall | FAIL/giới hạn | `nominal_rerun_all_2/world_stats.csv`: 1,0447 s trước arm |
| Hồi quy pytest, ROS build | PASS | 149/149; 2 packages |
| Stress tăng tải, chuyển động, PPO/SAC, dừng 0,85 s | NOT RUN | Ngoài phạm vi B69–B74 |

Không push, merge, đổi `main`, checkpoint, bằng chứng lịch sử hoặc Overleaf. Kết quả này chỉ quyết định cổng zero-command của B69–B74. Xem phân tích chi tiết và raw logs ở `simulator_stability_analysis.md`, `simulator_resource_profile.md`, `reset_reliability_verification.md`, `../evidence/simulator_stability/`.
