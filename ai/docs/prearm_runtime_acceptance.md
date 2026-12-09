# B81–B86: quyết định cổng runtime trước arm

**FAIL / BLOCKER — dừng tại Gate 1, SAC motion NOT RUN.** Điều kiện bắt buộc 10 preflight zero-only an toàn liên tiếp không đạt: loạt kiểm nghiêm ngặt có **9/10 PASS**, lượt 10 watchdog `expired` trước stop. Loạt cũ có 10/10 mã thoát 0 nhưng chỉ 9/10 đạt safety, vì harness chưa kiểm latch trước stop; không đổi tên lượt FAIL đó thành PASS. Lỗi subscription RuntimeError gốc không tái hiện đủ để xác định topic; diagnostic có một SIGSEGV khác. Vì vậy không xác nhận nguyên nhân gốc đã được giải quyết, dù tách recorder đã khắc phục service timeout trong các phiên được thử.

| Điều kiện | Kết quả |
|---|---|
| Giữ working tree và FAIL lịch sử | PASS; bản sao diff/tar ngoài repo, raw B75 và B81 còn nguyên |
| Một clock/owner ROS và Gazebo tại cổng | PASS trong 20 phiên có snapshot; GID/địa chỉ lưu thô |
| Fresh clock, watchdog, sensor và zero-only preflight ổn định 10 lần | **FAIL: 9/10** loạt nghiêm ngặt |
| Safe arm/re-arm sau reset | PASS 10/10 zero-only (5 all, 5 time_only) |
| Không phát nonzero trong các trace có CSV | PASS cho 20 preflight + 10 re-arm; diagnostic đầu không đủ CSV để kết luận publication |
| Subscription cụ thể gây RuntimeError gốc | **UNVERIFIED**; trace gốc thiếu topic, không tái hiện đúng ngoại lệ |
| Hồi quy pytest | PASS: 149 passed in 13,07 s |
| Build ROS | PASS: 2 packages finished |
| SAC/PPO motion, training, benchmark | NOT RUN |

Lệnh thực tế: `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .../.venv/bin/python -m pytest ai/tests -ra`; `colcon --log-base ... build --base-paths src --packages-select robot_aplus_description robot_aplus_simulation ...`; `timeout -k 12s 85s .../.venv/bin/python ai/scripts/verify_policy_navigation.py --phase preflight --output UNIQUE_PATH`; `timeout -k 12s 80s .../.venv/bin/python ai/scripts/verify_clock_rearm.py --reset-mode all|time_only --output UNIQUE_PATH`. Mỗi lượt source ROS Jazzy/build install, đặt `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, ROS_DOMAIN_ID riêng và `GZ_PARTITION=robot_aplus_qualification_*`. Exact shell loops, stdout, CSV và traces ở `../evidence/subscription_recovery/`.

Thay đổi source chỉ ở harness và recorder clock read-only; không sửa supervisor, bridge, Gazebo watchdog, ROS distro hoặc giới hạn an toàn. Để mở cổng ở lượt sau cần đo đồng thời zero publish ROS và receipt Gazebo với timestamp monotonic độc lập, tìm chặng gây gap >300 ms; thêm trace subscription trước C take nếu RuntimeError tái hiện, rồi chứng minh 10/10 preflight không latch với đúng cấu hình. Không tự chạy SAC sau FAIL này. Không commit/push/merge hoặc đổi main/Overleaf.
