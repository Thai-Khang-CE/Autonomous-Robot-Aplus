# Báo cáo triển khai Stage A — Offline Policy Integration

Ngày kiểm thử 2026-12-01, Ubuntu 24.04.5 WSL2, Python 3.12.3, NumPy 2.5.4, Torch 2.15.0+cpu, Gymnasium 1.4.0, SB3 2.9.2 và pytest 9.2.0. Kiểm tra remote `main` ở `063012aa6fc618045ee6b0875ef1aaf56db14306`. Checkout local sạch tại `58e74dd` trước thao tác. Đã fetch, `git merge --ff-only FETCH_HEAD` và tạo `feat/gazebo-policy-adapter`. Source thay đổi nằm trong working tree của nhánh mới. PR #3 đã merge trước Stage A. `main` local và remote vẫn cùng commit đã xác minh.

| Task | Trạng thái | Deliverable và kết quả |
|---|---|---|
| A01 | PASS | Runtime PPO/SAC inference CPU, SHA pin và xác minh Gymnasium spaces. Hai checkpoint lịch sử chạy được. [Xác minh runtime](policy_runtime_verification.md) |
| A02 | PASS | Tám tia, goal distance/bearing thành observation float32 11D. Test parity synthetic và replay scan thật. [Observation](observation_compatibility.md) |
| A03 | PASS | Decode action, cap và slew, guard, watchdog và trạng thái stop. Test đối chiếu DiffDrive Xacro. [Safety](safety_validation.md) |
| A04 | PASS | Unit/offline integration tests gồm scan, timestamp, model và action lỗi. Replay PPO/SAC dùng scan recorded và pose/goal/clocks tổng hợp. |
| A05 | PASS phân tích | Đã kiểm tra source, config và evidence discovery. Phép thử deterministic reset **NOT RUN**. Xem điều kiện bên dưới. |
| A06 | PASS | 90 pytest, pip check, hai environment checker, 800 bước regression parity, hai replay checkpoint và kiểm tra diff. |

## A05 — Điều kiện reset tất định

Trong bằng chứng readiness, Gazebo Harmonic quảng bá `/world/aplus/control` (WorldControl) và `set_pose` (Pose) cùng `create` / `remove`. Stage A đọc lại `simulation.launch.py`, hai world SDF, DiffDrive Xacro và `obstacle_patrol.cpp`. Launch dùng `gz sim -r`, spawn model từ `robot_description`, đặt `use_sim_time` cho các node liên quan. Cả hai world đặt physics step 1 ms. Plugin obstacle điều khiển target theo `sin(f × sim_time)` bằng force dựa trên position/velocity joint hiện tại, nên cùng thời điểm target chưa đủ bảo đảm cùng trạng thái vật cản.

Điều kiện cần xác minh khi được duyệt Stage B:

1. Chốt world hash, seed/geometry, checkpoint SHA, pose và twist ban đầu, goal và frame. Pause và vô hiệu đường điều khiển cũ. Xác nhận reset clocks, wheel/joint velocity, DiffDrive odometry, trạng thái vật cản và feedback contact. Teleport pose chỉ giải quyết một phần các trạng thái này.
2. Xác minh service ở đúng world và mode. Đối chiếu `WorldControl` pause/reset/step với clock thực. Đo 200 bước vật lý tương ứng 0,2 s theo cấu hình, kiểm tra số tick và timestamp mỗi lần gọi.
3. Khi đổi epoch, loại dữ liệu bridge/TF của episode trước. Tạo adapter mới sau khi xác nhận reset, chờ scan, odom và TF mới đồng bộ. Xác lập lại quan hệ goal với odom. Lặp cùng seed và input ở nhiều lần reset rồi so sánh pose, trajectory, contact, observation và timestamps trong dung sai đặt trước.
4. Chốt định nghĩa success, collision và timeout trong Gazebo. SDF có contact sensor của vật cản; chưa có bằng chứng về tín hiệu va chạm đầy đủ của robot. Liveness và stop phải được xác minh trước chạy policy live.

**NOT RUN:** gọi reset/step services, đo deterministic replay Gazebo, nối ROS publisher/watchdog live, closed-loop navigation, benchmark, training và hardware validation.

## A06 — Bằng chứng và tái chạy

Trong lượt này dùng interpreter của venv Poetry đã có ở clone audit và đặt `PYTHONPATH="$PWD/ai/src"` để trỏ vào source của nhánh Stage A. Đã xác minh bằng `robot_aplus_rl.__file__`. Không đổi dependency lock hoặc cài thêm gói.

| Kiểm tra | Lệnh hoặc nguồn | Kết quả |
|---|---|---|
| Test suite | `timeout 150s python -m pytest -o addopts= -p no:cacheprovider -q` | 90 passed trong 18,57 s, exit 0. Gồm 48 ca có sẵn và 42 ca mới. |
| Phiên bản và dependencies | `python -m pip check`, import phiên bản | Exit 0 |
| Hợp đồng số | `timeout 90s python ai/scripts/check_environment.py --output …/environment.json` | Gymnasium và SB3 PASS, không có warning. Exit 0 |
| Regression hành vi 2D | 800 bước với seed cố định trên archive local main và working tree nhánh | Digest và số lần reset khớp. Exit 0 |
| Checkpoint replay | `timeout 45s python ai/scripts/verify_offline_policy.py` cho mỗi checkpoint cùng scan 360 mẫu | PPO và SAC đều thoát 0, stale trả zero |
| Git integrity | `git diff --check`, so sánh source ROS, evidence và manifests với main | PASS. Scope thay đổi giới hạn ở code/test/docs Stage A. |

Log gốc nằm ngoài Git tại `~/robot_aplus_ws/stage_a_evidence/`.

| Log | SHA-256 |
|---|---|
| `automated-tests.log` | `053b5b593df903c2ba5d88b2a8860d4992b1fbdc74d1273d260edb3d9a11517d` |
| `environment.json` | `cb82c963c3a95d4cfad763140acbc1413e1a18de7aec706eac763933c26a93d6` |
| `checkpoint-replay.log` | `1b9a030187ee0d01bc804b1511ab34ea94ef09af761a668c5d9d5414b9013e68` |
| `numerical-parity.log` | `f400c41acf7e5707f7fa08ab4a312d6b2a4e0f45f20b969b9a34e3f29ceb7e25` |

Stage A dừng ở review. Rủi ro trước khi dùng runtime live gồm lệch phân phối LiDAR, saturation của action đã huấn luyện, deadline và stop khi inference block, và tính tất định của reset với vật cản chuyển động. Giữ nguyên checkpoint, evidence cũ, Overleaf và source ROS/Gazebo.
