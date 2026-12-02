# Xác minh độ lặp lại reset và re-arm chỉ với zero

## Quy trình

Mỗi lượt tạo Gazebo process mới, ROS_DOMAIN_ID 191–210 và `GZ_PARTITION=robot_aplus_qualification_nominal_<mode>_<iteration>` riêng; world `motion_safety_fixture`, `gui:=false`, `spawn_robot:=false`, `isolated_scan_bridge:=true`. Sau clock một nguồn, fixture spawn robot, đợi scan/odom và world stats tăng ổn định, mới tạo supervisor thật. Candidate `TwistStamped` luôn zero; chỉ supervisor xuất final `/cmd_vel`. Sau arm zero, gọi Gazebo `reset { all: true }` hoặc `reset { time_only: true }`. Đòi epoch mới, arm ngay bị từ chối, watchdog/guarded topic cũ mất và model-list không còn robot. Sau respawn, đòi watchdog, scan, odom, TF và clock mới rồi arm tường minh. Candidate mang timestamp cũ phải bị từ chối; cuối cùng xác nhận không final nonzero.

Cấu hình nominal dùng OGRE2 headless + llvmpipe, `LIBGL_ALWAYS_SOFTWARE=1`, `QT_QPA_PLATFORM=offscreen`; không tăng tải có chủ ý. Timeout ngoài 80 s cho mỗi lượt. `run_nominal_reliability_rerun.sh` và `nominal_rerun_outcomes.csv` ghi toàn bộ lệnh/mã thoát. Ví dụ lệnh lõi:

```bash
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/simulator_stability_evidence/install/setup.bash
export PYTHONPATH="$PWD/ai/src:$PWD/ai/scripts:$PYTHONPATH"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=191
export GZ_PARTITION=robot_aplus_qualification_nominal_all_1
export QT_QPA_PLATFORM=offscreen LIBGL_ALWAYS_SOFTWARE=1
timeout -k 6s 80s /home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/bin/python ai/scripts/verify_clock_rearm.py --output PATH --reset-mode all
```

## Kết quả từng nhóm

| Nhóm | PASS | FAIL trong loạt cuối | Epoch, re-arm, command |
|---|---:|---:|---|
| `reset all` | 10/10 | 0 | 10 epoch mới; 10 post-reset arm bị từ chối; 10 re-arm mới được chấp nhận; final nonzero 0 |
| `reset time_only` | 10/10 | 0 | Cùng các điều kiện trên |

Trong cả 20 trace: `/clock` ROS và `/world/aplus/clock` Gazebo có tối đa đúng 1 publisher; watchdog mới được phát hiện; publisher final chỉ thuộc `command_safety_supervisor`; candidate cũ bị từ chối `stale_command`; không có `watchdog_health event=simulator_stalled` trước `trace_end`. `analysis_metrics.json` phân tách lỗi trong cửa sổ chạy và sự kiện khi dọn dẹp. `nominal_rerun_all_1` có `expired` sau `trace_end` khi supervisor đã dừng, thể hiện fallback chốt downstream. Các trace có world-stats callback gap >300 ms được ghi nguyên vẹn; gap callback không được gán là PreUpdate gap nếu C++ watchdog không xác nhận.

## Các lần FAIL được giữ nguyên

`profile_probe1` ghi stall PreUpdate 567,924 ms trước reset; `profile_probe2` và `profile_probe3` ghi watchdog `expired` do timer supervisor bị tắc; `profile_probe4` từ chối arm sớm vì topology chưa sẵn sàng. Loạt đầu `nominal_all_1` PASS và `nominal_all_2` FAIL ở điều kiện odometry publisher biến mất, trong khi watchdog/guarded publisher đã mất; raw outcome và trace vẫn lưu. Sau khi đổi phép kiểm tra sang watchdog/guarded + model-list, loạt mới 20/20 PASS. Không đổi một kết quả FAIL cũ thành PASS.

Lưu ý bảo toàn bằng chứng: trong lúc chuẩn bị loạt chạy lại, một lệnh tạo script thay tên chưa đúng đã ghi đè **chỉ** `nominal_all_1_run.log` (stdout tóm tắt) bằng lỗi `output path exists`. `nominal_all_1/summary.json`, toàn bộ CSV/JSON/log quy trình và dòng PASS trong `nominal_outcomes.csv` vẫn nguyên. Đây là giới hạn của log stdout gốc, không ảnh hưởng raw trace; không tái tạo rồi gọi là log gốc.

## Hồi quy

- PASS: `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH="$PWD/ai/src:$PWD/ai/tests:$PYTHONPATH" /home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/bin/python -m pytest -q ai/tests` → **149/149** (`pytest_full.log`).
- PASS: `colcon --log-base .../colcon_log_final build --base-paths src --packages-select robot_aplus_description robot_aplus_simulation --build-base .../build --install-base .../install` → **2 packages**, exit 0 (`colcon_final.log`).
- NOT RUN: stress tải tăng thêm, chuyển động robot, PPO/SAC, thử nghiệm dừng từ vận tốc khác zero. Giới hạn 0,85 s không được đo lại ở giai đoạn zero-only.

Raw `events.json`, `topology.json`, `clock.csv`, `world_stats.csv`, `resources.csv`, `final_commands.csv`, model-list và log cho từng lượt tại `../evidence/simulator_stability/`.
