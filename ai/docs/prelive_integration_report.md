# Báo cáo Stage B0 — Pre-live Safety Verification

Ubuntu 24.04.5 WSL2, ROS 2 Jazzy, Python 3.12.3, SB3 2.9.2 và Torch CPU 2.15.0. Local main vẫn ở `063012aa6fc618045ee6b0875ef1aaf56db14306`. Làm việc trên `feat/gazebo-policy-adapter`.

| Task | Kết quả | Bằng chứng |
|---|---|---|
| B01 | PASS | Rà diff và log Stage A. Staged đúng 13 file văn bản, kiểm tra `git diff --cached --check`, binary numstat và mẫu credential trong diff. Chạy lại 90 pytest PASS, exit 0. Commit cục bộ `f9beac8b28d8c1f8d82b63ad46ae1a53dc0ecc81`. |
| B02 | PASS | So sánh năm kịch bản tổng hợp và một scan Gazebo đã ghi. Xacro expand xác nhận origin, hướng và độ cao. [Đối chiếu cảm biến](sensor_equivalence_report.md) |
| B03 | PASS ngoại tuyến | Supervisor tách tiến trình và lặp theo đồng hồ steady. Test worker block trong inference vẫn cắt candidate cũ. |
| B04 | PASS cấu hình và mock | Worker chỉ phát candidate TwistStamped trên `/cmd_vel_policy`. Supervisor sở hữu output Twist `/cmd_vel` trong cấu hình này. Kiểm tra cạnh tranh publisher bằng graph guard. |
| B05 | PASS ngoại tuyến | Injection stale, scan/frame lỗi, thiếu TF, lệnh không hữu hạn, policy block và emergency stop. [Bằng chứng an toàn](command_safety_verification.md) |
| B06 | PASS | 117 pytest trong 9,44 s, gồm 90 ca cũ và 27 ca mới. Gymnasium và SB3 checker PASS, exit 0. Supervisor import với ROS Jazzy và không nạp Torch/SB3. |

## Lệnh đã chạy

B01 dùng interpreter của venv Poetry đã xác minh trong Stage A với source hiện hành qua PYTHONPATH. B06 chạy từ repo root. Tắt autoload plugin pytest để tránh plugin launch-testing của ROS nạp các phụ thuộc hệ thống ngoài suite ngoại tuyến.

```bash
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/ai/src:${PYTHONPATH:-}"
export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
py="$HOME/robot_aplus_ws/audit_sandbox/ai_source/.venv/bin/python"
out="$HOME/robot_aplus_ws/stage_b0_evidence"
timeout 150s "$py" -m pytest -o addopts= -p no:cacheprovider -q -s
timeout 90s "$py" ai/scripts/check_environment.py --output "$out/environment.json"
```

Raw logs ngoài Git trong `~/robot_aplus_ws/stage_b0_evidence/`. `stage-a-review.log` có 90 kết quả B01. `sensor-comparison.json` chứa từng vector và metric cảm biến. `description.urdf` là Xacro đã expand. `prelive-tests.log` ghi phiên bản, thời gian, 117 pytest, tuổi candidate tại lúc zero và checker.

**NOT RUN** · ROS DDS end-to-end, chặn publisher ngoài hệ thống, Gazebo nhận zero và phanh, deterministic reset, chuyển động mô phỏng vòng kín và hardware. Các kết quả B0 là điều kiện để xem xét, chưa chứng minh dừng fail-safe nếu supervisor, bridge hoặc controller mất kết nối. Stage B1 chờ phê duyệt riêng.
