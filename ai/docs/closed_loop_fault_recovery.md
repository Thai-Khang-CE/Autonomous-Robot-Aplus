# B48–B49: phục hồi lỗi vòng kín

**Không chạy thêm fault injection khi policy đang di chuyển.** Cổng pre-arm SAC thất bại nên các lượt tiếp theo đã dừng, đúng yêu cầu không tiếp tục sang policy hoặc scenario khác sau một safety-gate failure. Không có kết quả mới cho sensor loss, inference failure hay emergency stop với SAC 0,8 s.

Bằng chứng đã có từ B1b và B38–B44 được giữ nguyên:
- [PPO sensor loss cũ](../evidence/controlled_navigation/ppo_sensor_loss3.log): robot đã di chuyển rồi dừng theo pose 0,120 s và odometry 0,130 s; status `stale_feedback`.
- [PPO inference timeout cũ](../evidence/controlled_navigation/ppo_timeout_run5.log): dừng theo pose 0,190 s và odometry 0,232 s; `stale_command`.
- [SAC emergency stop ngắn cũ](../evidence/controlled_navigation/sac_estop2.log): dừng theo pose 0,018 s và odometry 0,035 s.
- [PPO event dừng 0,8 s B38–B44](../evidence/stop_latency/ppo_original_rerun/event_timeline.json): watchdog nhận event có ID trước lease expiry; pose 0,024 s và odometry 0,051 s.
- [Mất supervisor](../evidence/stop_latency/fallback_supervisor.log) và [mất bridge](../evidence/stop_latency/fallback_bridge.log) sau thay đổi watchdog: fallback `expired` vẫn dừng từ vận tốc khác zero trong 0,337 s và 0,286 s theo odometry.

Các số cũ là bằng chứng của các lượt riêng, **không** được tính thành PASS cho fault case B48–B49 chưa chạy. Lượt SAC hiện tại giữ robot đứng yên nhờ clock-rewind latch; đây là hành vi fail-safe nhưng chưa giải thích được nguồn rewind. Cần ghi thô `/clock` và dấu thời gian nhận từng mẫu, phân biệt nguồn clock trùng/lùi với startup, rồi xác minh lại pre-arm trong một lượt mới được phê duyệt trước khi cho chuyển động.
