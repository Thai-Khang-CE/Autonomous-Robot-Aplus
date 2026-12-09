# Quyết định readiness sau B75–B80

**Quyết định hiện hành2026-12-08:** blocker tích hợp/startup đã được gỡ theo22 kiểm tra có chứng cứ;10/10 zero-only, bounded PPO/SAC/fault, supervisor/bridge SIGSTOP và SIGKILL đều đạt đúng phạm vi. [Trang trạng thái cổng hiện hành và raw evidence](b1b_gate_status.md). Full goal navigation/Stage C chưa hoàn tất; các trạng thái và failures dưới đây là lịch sử, không relabel.


## Trạng thái hiện tại sau SAC 0,8 s

**B1b BLOCKED.** Batch zero-only độc lập đạt 10/10 và arc-stop PASS, nhưng SAC controlled run FAIL: 11 candidate nonzero, 0 final nonzero, không có chuyển động/goal completion; supervisor và worker ghi
clpy._take_subscription RuntimeError. Không chạy PPO/retry/long navigation sau failure. Lịch sử 304,510 ms và 318,592 ms vẫn UNRESOLVED. Stage C **BLOCKED / NOT RUN** do không có task definition. Chi tiết và raw evidence tại [báo cáo SAC](sac_motion_qualification.md) và ../evidence/b1b_motion_gate_2026-12-06/.

## Quyết định preflight trước đó (lịch sử; bị trạng thái mới phía trên supersede)

**BLOCKED tại Gate 1; không cho phép SAC 0,8 s.** Bài dừng arc ngắn đã PASS với pose và odometry thực, nhưng preflight zero-only cập nhật FAIL do supervisor crash trong rclpy subscription take và điều kiện owner duy nhất `/cmd_vel` không đạt. Quy tắc dừng ở cổng bắt buộc được áp dụng ngay: không tự chạy lại, không khởi động SAC, không mở rộng navigation.

| Hạng mục | Trạng thái | Bằng chứng |
|---|---|---|
| Mã an toàn, clock, watchdog và checkpoint được kiểm | PASS | source, B69–B74, hash SAC trong manifest |
| Preflight zero-only đầu và abort độc lập | PASS | `policy_preflight`, `stop_preflight` logs |
| Dừng từ arc chuyển động với mã hiện tại | PASS | 0,004883 s Gazebo; 0,020424 s odom; ngưỡng 0,85 s |
| Preflight cập nhật trước SAC | **FAIL** | supervisor `RuntimeError`, assert owner; watchdog `expired` và wheel zero |
| SAC worker tạo candidate, robot SAC di chuyển, stop SAC | **NOT RUN** | Cổng 1 chưa đạt; không có worker hoặc arm trong phiên FAIL |
| SAC đạt goal, navigation dài, benchmark | **NOT RUN** | Ngoài phạm vi và chưa được phép |
| Hồi quy Python | PASS | 149 passed in 5,62 s, `regression/pytest.log` |
| ROS build | PASS | 2 packages, `regression/colcon.log` |
| Push/merge/main/Overleaf/checkpoint edit | NOT RUN | Không thực hiện |

Thay đổi chưa commit chỉ gồm harness `verify_policy_navigation.py`, `.gitattributes`, ba báo cáo và bằng chứng mới. Harness đã thêm giới hạn 0,60 s từ supervisor arm cùng abort 0,70 s, trace clock/epoch và kiểm owner sau stop, nhưng phần này chưa được xác minh bằng SAC. Cần xác định subscription nào làm supervisor crash, ghi endpoint `/cmd_vel` tại thời điểm lỗi, rồi thực hiện lại **preflight zero-only** trong một phiên mới sau khi sửa. Chỉ khi gate đó PASS mới xét đến SAC motion theo phê duyệt mới; không suy đoán từ bài arc PASS rằng SAC an toàn.

Raw data: `../evidence/sac_motion_qualification/`. Không có commit, push hoặc merge trong lượt này.


## Cập nhật sau 10/10 zero-only và một SAC test — 2026-12-06

Zero-only readiness qualification mới **PASS 10/10** (manifest `2e5474ab82cc78b64273291cf81a54b8dbb79b02cbc07c5cebcc6bb77878a8ee`); bài arc stop trên mã/binary hiện hành PASS trong 0.0117 s theo pose và 0.0343 s theo odometry. Một SAC bounded policy test sau đó **FAIL**: 11 nonzero policy candidates nhưng 0 nonzero final commands, không có displacement, và cả supervisor/worker traceback trong generic rclpy subscription take. Watchdog/emergency stop giữ zero targets và correlated stop path được observed. Dừng ngay theo safety gate; PPO, retry SAC và longer navigation **NOT RUN**. Stage B1b overall **BLOCKED**. Xem [báo cáo SAC](sac_motion_qualification.md), [qualification 10 lượt](prearm_10_run_qualification.md) và raw evidence `../evidence/b1b_motion_gate_2026-12-06/`.

Stage C không có scope/checklist định nghĩa trong repository hoặc tài liệu handoff đang có; xem `stage_c_scope_inventory.md`. Không tự đặt nội dung Stage C hoặc tuyên bố complete.


## Latest bounded-motion decision (2026-12-08)

The prior SAC no-motion run remains a historical **FAIL**, but its measured immediate cause (642.668 ms CLI arm transaction exceeding the 0.5 s window) is addressed for the tested configuration by a pre-warmed native Gazebo service client. Reverified positive/negative arcs and one SAC bounded policy run produced actual pose/odometry motion and stopped under 0.85 s with watchdog limits unchanged. The SAC smoke did not improve goal distance or reach the goal. Thus the bounded policy motion/stop gate is **PASS for this fingerprint**; goal navigation, PPO on the same fingerprint, policy-active fault injection in this cycle, and extended runs are **NOT RUN**. Historical 304.510 ms watchdog expiry, 318.592 ms publish delay, and subscription RuntimeError remain **UNRESOLVED**. Stage C motion remains **NOT AUTHORIZED**. See [full bounded requalification evidence](b1b_bounded_policy_motion_qualification_2026-12-08.md).


## Cập nhật sau PPO 0,8 s — trạng thái tích hợp (2026-12-08)

PPO bounded 0,8 s mới nhất **FAIL** ở assertion hậu dừng của harness, không phải ở verifier dừng vật lý: một wheel-target sample cũ xuất hiện trước khi supervisor có thời gian publish/propagate zero. Re-analysis raw trace bằng acceptance verifier hiện hữu cho thấy dừng trong 23,423 ms Gazebo và 19,319 ms odometry, dưới ngưỡng 0,85 s; không có final nonzero sau terminal và target không tái kích hoạt. Raw run vẫn giữ nhãn **FAIL**; harness đã sửa nhưng lượt tích hợp xác nhận lại **NOT RUN**. Vì vậy không suy rộng từ offline re-analysis thành B1b completion. B1b bounded PPO 0,8 s đang **BLOCKED/NOT REVERIFIED**; Stage C motion và benchmark tiếp tục **NOT AUTHORIZED / NOT RUN**. Các historical timing/subscription causes vẫn **UNRESOLVED**. Xem [focused report](b1b_ppo_bounded_stop_harness_correction_2026-12-08.md).
