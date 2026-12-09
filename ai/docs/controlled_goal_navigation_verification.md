# Pilot goal chức năng PPO/SAC — 2026-12-08

**PASS trong phạm vi pilot chức năng riêng.** PPO và SAC dùng checkpoint seed 0 đã pin hash, 11D adapter hiện hành, wheel odometry, cùng đường candidate → supervisor → bridge → watchdog → DiffDrive. Không retrain và không đưa ground truth vào policy.

Goal cách 0,60 m thẳng trước robot, ngoài bán kính thành công 0,25 m. Đoạn đi đã được kiểm tra clearance với radius 0,209 m + margin 0,05 m tại 61 điểm. Đây là pilot ngoài benchmark; không sửa ID/start/goal của 390 scenario đã freeze.

| Policy | Outcome | Thời gian tới goal sim (s) | Ground-truth distance (m) | Hold quan sát sim (s) |
|---|---|---:|---:|---:|
| SAC | success | 6.592 | 0.248391 | 1.012 |
| PPO | success | 6.684 | 0.247908 | 1.020 |

Success được tính bằng Gazebo pose, không dùng riêng trạng thái goal_reached của worker. Hàng success CSV độc lập xác nhận khoảng cách ≤0,25 m, |v|≤0,003 m/s, |ω|≤0,005 rad/s, dwell ≥1 s mô phỏng. Không ghi nhận contact events; các endpoint contact được kiểm tra.

Robot đã đứng yên trong goal hold trước terminal stop request; do đó stop metrics tại kết thúc goal chỉ xác minh giữ dừng, không phải phép đo moving-stop. Bằng chứng dừng từ nonzero nằm trong sáu pulse qualification riêng trên cùng profile: `ai/evidence/candidate_physics_motion_20261208/qualification_summary.json`.

## Giới hạn bắt buộc giữ

Scenario validation gốc có chuyển hướng lớn vẫn TIMEOUT sau 120 s mô phỏng: SAC GT 0,56980 m, PPO GT 0,51567 m. Odometry đã báo goal ở khoảng 0,248 m, cùng lúc vị trí ước lượng và thực tế lệch khoảng 0,42–0,43 m. Pilot thẳng thành công không loại trừ sai số khi quay, không phải một benchmark thắng lợi và không thay thế các run âm.

B1b pipeline đã chứng minh điều khiển policy, chuyển động, tới goal đơn giản và dừng trong các profile được đo. Stage C accuracy/held-out comparison chưa hoàn thành. Cần audit frame/odometry và localization trước batch; không tự đổi goal hoặc success radius để khớp odometry.

Evidence: `ai/evidence/controlled_goal_navigation_20261208/`, đặc biệt `functional_goal_acceptance.json`, `controlled_goal_pilot_manifest.yaml` ở evidence policy physics2ms, mỗi run có `result.json`, raw CSV/JSONL, independent_full_episode_audit và continuous clock guard logs. Không commit/push/merge.
