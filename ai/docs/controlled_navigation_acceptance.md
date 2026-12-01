# B45–B50: quyết định chấp nhận Stage B1b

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
