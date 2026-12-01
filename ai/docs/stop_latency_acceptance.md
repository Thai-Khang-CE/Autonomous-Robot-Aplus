# B43–B44: chấp nhận latency dừng

Ngưỡng gốc giữ nguyên: trigger→xác nhận dừng ≤ **0,85 s wall monotonic** ở cả odometry lẫn Gazebo pose; residual translation ≤0,04 m, residual rotation ≤0,03 rad. Tốc độ odom phải ≤0,003 m/s và ≤0,005 rad/s, pose Gazebo phải ổn định trong **0,20 s simulation time** (ít nhất bốn mẫu). Dừng được tính tại đầu cửa sổ ổn định, sau khi toàn bộ cửa sổ đã được quan sát. Wheel target zero hoặc lệnh zero riêng lẻ không đủ để PASS.

| Lượt mới | Trigger→watchdog nhận | Trigger→supervisor thấy / phát zero | Trigger→odom giảm tốc | Trigger→Gazebo / odom dừng | Cơ chế | Kết quả |
|---|---:|---:|---:|---:|---|---|
| PPO ngắn 0,16 s | 0,004032 s | 0,007432 / 0,008958 s | 0,020212 s | 0,005281 / 0,061692 s | `emergency_stop` event | **PASS** |
| PPO cửa sổ 0,8 s, thử lại kịch bản FAIL | 0,005190 s | 0,014375 / 0,015919 s | 0,021343 s | 0,023823 / 0,050869 s | `emergency_stop` event | **PASS** |
| Mất supervisor, arc 0,02 m/s + 0,04 rad/s | Không dùng event | Không có supervisor | — | 0,292733 / 0,336278 s | watchdog `expired` | **PASS** |
| Mất bridge, cùng arc | Không dùng event | Không có bridge | — | 0,266395 / 0,286100 s | watchdog `expired` | **PASS** |

Trong lượt PPO 0,8 s, event `ppo-bounded_navigation-1052` được trigger wall 764.962256720; watchdog nhận 764.967447, supervisor thấy 764.976632058 và phát zero 764.978175316. Odom thấy giảm tốc tại sim 9,38; pose Gazebo xác nhận dừng tại sim 9,384, odom tại sim 9,4. Residual Gazebo: 0,000164 m và 0,000368 rad; odom cuối 0 m/s, 0 rad/s. Không có status `qualification_boundary` trước event hoặc sau nó trong lượt này. Robot chỉ giảm khoảng cách đến goal 0,795 m: **không hoàn thành navigation**.

Bản FAIL cũ `ppo_nav1` vẫn [lưu nguyên](../evidence/controlled_navigation/ppo_nav1.log) và không được tính là PASS. Lượt SAC 0,8 s, điều hướng dài hơn, va chạm bằng contact sensor và benchmark chính thức đều **NOT RUN**. Kết quả này chỉ chấp nhận đường dừng tại envelope thấp, fixture cô lập và cửa sổ 0,8 s đã thử; chưa cho phép mở rộng navigation.

Lệnh hồi quy: `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 timeout 150s python -m pytest -o addopts= -p no:cacheprovider -q ai/tests` → **134 passed in 25.75s**. Lệnh build: `colcon --log-base ... build --packages-select robot_aplus_description robot_aplus_simulation --base-paths src --build-base ... --install-base ... --event-handlers console_direct+` → **2 packages finished**. Mỗi Gazebo probe dùng `timeout -k 12s`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, ROS domain/Gazebo partition riêng và fingerprint preflight đúng binary. [Log, timeline, CSV và manifest](../evidence/stop_latency/) là bằng chứng cho các con số trên.
