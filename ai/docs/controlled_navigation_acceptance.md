# B45–B50: quyết định chấp nhận Stage B1b

**Quyết định hiện hành2026-12-08:** blocker tích hợp/startup đã được gỡ theo22 kiểm tra có chứng cứ;10/10 zero-only, bounded PPO/SAC/fault, supervisor/bridge SIGSTOP và SIGKILL đều đạt đúng phạm vi. [Trang trạng thái cổng hiện hành và raw evidence](b1b_gate_status.md). Full goal navigation/Stage C chưa hoàn tất; các trạng thái và failures dưới đây là lịch sử, không relabel.


**Quyết định: KHÔNG CHẤP NHẬN hoàn tất B1b trong lượt này.** SAC 0,8 s không vượt qua cổng dữ liệu mới trước arm, nên các bước mở rộng PPO/SAC và thử fault đang chuyển động đều NOT RUN. Không sửa hoặc nới giới hạn dừng gốc 0,85 s.

| Hạng mục | Trạng thái | Bằng chứng |
|---|---|---|
| B45 kiểm tra commit/mã/bằng chứng | PASS | HEAD `e08c157`, working tree sạch ở đầu lượt; báo cáo stop latency, mã supervisor/watchdog và raw event đã đọc. |
| B46 event correlation và ngưỡng | PASS trong bằng chứng hiện có | Event PPO 0,8 s và fallback B38–B44 có trace; `STOP_TIME=0.85` không đổi. |
| B47 SAC 0,8 s | **FAIL pre-arm**; motion/stop NOT RUN | Worker `invalid_clock → clock_rewound`; không candidate khác zero đủ mới, không arm; pose đứng yên. [Log](../evidence/controlled_policy_navigation/). |
| B48 mở rộng thời lượng | NOT RUN | Cổng B47 không đạt; không chạy PPO hoặc SAC dài hơn. |
| B49 goal/fault cases mới | NOT RUN | Không có goal-directed trajectory, stop event mới hoặc fault injection đang chuyển động. |
| B50 hồi quy/build/review | PASS | `134 passed in 17.96s`, build 2 package trong 1 min 52 s; `git diff --check` PASS. |

Lệnh test thực tế: `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 timeout 150s python -m pytest -o addopts= -p no:cacheprovider -q ai/tests`. Lệnh build: `colcon --log-base /home/nvviet05/robot_aplus_ws/controlled_policy_evidence/colcon_logs build --packages-select robot_aplus_description robot_aplus_simulation --base-paths src --build-base /home/nvviet05/robot_aplus_ws/controlled_policy_evidence/build --install-base /home/nvviet05/robot_aplus_ws/controlled_policy_evidence/install --event-handlers console_direct+`. Raw stdout, launch/worker/supervisor/watchdog logs, pose CSV, test và build log có [manifest SHA-256](../evidence/controlled_policy_navigation/SHA256SUMS). Bằng chứng B1b/B38 cũ giữ nguyên.

Rủi ro chưa giải quyết: nguồn `/clock` lùi chưa được ghi thô, do đó không thể phân biệt lỗi startup với nhiều publisher hoặc thứ tự nhận; không được bỏ qua latch clock chỉ để robot chuyển động. Không có đo stop latency SAC 0,8 s, thử nghiệm dài hơn, contact sensor hay benchmark. Không có training, hardware, thay đổi checkpoint/Overleaf, push, merge hoặc thay đổi `main`. Các thay đổi lượt này chỉ là tài liệu và bản sao bằng chứng; không có commit mới được yêu cầu.


## Trạng thái mới nhất — zero-only gate PASS, SAC policy FAIL

Một batch độc lập sau parser/domain correction đạt **10/10 zero-only PASS**, sau đó bài stop arc ngắn PASS trong giới hạn gốc. SAC 0.8 s attempt đã arm hợp lệ nhưng policy output không trở thành lệnh cuối: 11 candidate nonzero, 0 final nonzero, robot không đo được chuyển động; worker và supervisor đều có `rclpy._take_subscription RuntimeError`. Watchdog giữ zero targets, correlated stop event được ghi. **Không đạt controlled policy navigation; Stage B1b không hoàn tất.** PPO/longer SAC/navigation/goal completion/benchmarks NOT RUN; goal SAC không đạt. Historical watchdog 304.510 ms và publish latency 318.592 ms vẫn UNRESOLVED. Raw evidence trong `../evidence/b1b_motion_gate_2026-12-06/`; chi tiết ở `sac_motion_qualification.md`.


## Cập nhật xác minh Gate 1

[Quyết định Gate 1](b1b_gate_resolution_2026-12-06.md) ghi các kết quả chuyển động ngắn đạt ngưỡng dừng và lý do Gate 1 vẫn BLOCKED.


## Cập nhật chuyển động trên cấu hình loopback

[Chuỗi kiểm định B1b mới](loopback_motion_acceptance.md) đã đạt preflight, moving-stop, SAC và PPO ngắn trên cấu hình loopback. SAC và PPO tiến về đích nhưng chưa tới đích.
