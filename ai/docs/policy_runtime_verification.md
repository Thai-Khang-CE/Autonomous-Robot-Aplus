# A01 — Xác minh runtime suy luận PPO/SAC

`robot_aplus_rl.policy_runtime.PolicyRuntime.load` chọn PPO hoặc SAC tường minh. Caller cung cấp SHA-256 từ nguồn đã xác minh. Runtime đọc file ở chế độ read-only, kiểm tra digest rồi đưa đúng chuỗi byte đó cho SB3 trên CPU. SHA-256 xác nhận danh tính artifact. Chỉ dùng checkpoint từ nguồn đáng tin vì SB3 có thể deserialize dữ liệu Python. Box của model phải khớp shape, dtype và bounds của observation 11 chiều, action 2 chiều. `predict` dùng `torch.inference_mode()` và `deterministic=True`, xác minh cả đầu vào lẫn action trả về.

## Checkpoint dùng trong replay

Nguồn file Windows là `C:\Users\Viet.Nguyen.Van\projects\robot-aplus-week9-rl\results`. Hash tham chiếu lấy từ các dòng `historical / seed 0 / all` trong [final_metrics.csv](../evidence/hyperparameter_search/final_metrics.csv) của PR #3 đã merge. Hai ZIP khớp hash trong lần load Stage A. File tại nguồn được giữ nguyên.

| Mô hình | Đường dẫn tương đối | SHA-256 |
|---|---|---|
| PPO | `ppo/extended_seed0/final_model.zip` | `0c4f66119aa1ad32b08a89e192f206de455d395fc8a3a02cf201c4cb0ba420b5` |
| SAC | `sac/extended_seed0/final_model.zip` | `9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54` |

Đã replay LaserScan indoor 360 mẫu trong `~/robot_aplus_ws/setup-logs/scan-indoor-default.yaml`, timestamp gốc 4,0 s, SHA-256 `6986a3d3702d7cc1b1728346d3928087a97ce4cf5a2639cae203561d599ec521`. Odom ghi riêng ở 4,98 s vượt ngưỡng skew 0,15 s. Do đó replay dùng scan thật với pose, goal và đồng hồ tổng hợp. Pose là `(0,0,0)` trong `odom`, goal `(2,0)`. Không ghép dữ liệu khác thời điểm thành sample live.

| Mô hình | Action normalized quan sát được | Target sau cap (m/s, rad/s) | Tick đầu sau arming ở Δt 0,2 s | Tick dữ liệu cũ 0,4 s |
|---|---|---|---|---|
| PPO | (1,000000, −0,618654) | (0,25, −0,70) | (0,024, −0,12) | `stale_input`, (0, 0) |
| SAC | (0,892406, −0,226438) | (0,25, −0,339657) | (0,024, −0,12) | `stale_input`, (0, 0) |

Cả hai replay thoát 0 và lặp predict trên cùng observation cho action giống hệt. Unit tests bao phủ ZIP tạm của PPO/SAC tạo không qua training, xác minh hash trước deserialize, model có space khác, observation sai và action không hữu hạn.

## Chạy lại từ repo root

Sử dụng Python từ môi trường Poetry đã cài lock, hoặc interpreter tương thích với `PYTHONPATH=ai/src`.

```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 poetry run python \
  ai/scripts/verify_offline_policy.py --algorithm ppo \
  --checkpoint /path/to/ppo/extended_seed0/final_model.zip \
  --expected-sha256 0c4f66119aa1ad32b08a89e192f206de455d395fc8a3a02cf201c4cb0ba420b5 \
  --scan "$HOME/robot_aplus_ws/setup-logs/scan-indoor-default.yaml"
```

Log kết quả ở `~/robot_aplus_ws/stage_a_evidence/checkpoint-replay.log`. Kết quả xác minh suy luận ngoại tuyến. Hiệu năng điều hướng và độ trễ live chưa được đo.
