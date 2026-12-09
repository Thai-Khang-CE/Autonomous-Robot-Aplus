# Trạng thái cổng tích hợp B1b hiện hành

**Cập nhật2026-12-08 — blocker startup/command-path đã được gỡ trên các profile và boot đã kiểm định.** Đây là trang trạng thái hiện hành; các PASS/FAIL/BLOCKED trong báo cáo cũ là lịch sử theo run/fingerprint. Không relabel failure cũ và không tuyên bố toàn bộ B1b/Stage C đã hoàn tất.

## Quyết định theo phạm vi

| Phạm vi | Trạng thái hiện hành | Căn cứ |
|---|---|---|
| Root configuration: WSL guest clock-rate defect | **CORRECTED** trong boot đã đo | QPC64.792384s vs MONOTONIC62.778864s trước sửa; sau tắt guest timesyncd, final34.415572s vs34.416562s, +28.78ppm; Hyper-V sync giữ nguyên |
| Startup/pre-arm nominal | **PASS10/10** |1237 final commands toàn zero, max lease143.537ms, owner/clock/epoch/sensor/downstream freshness hợp lệ |
| Original bounded arc và negative angular motion | **PASS** | Arc stop .016734/.019163s; negative spin .015686/.023288s, actual yaw−.009372rad |
| PPO/SAC0.8s policy movement/stop | **PASS** | Chuyển động đo bằng Gazebo/odom, SHA checkpoint khớp; stop maxima.207192/.207634s |
| Correlated E-stop SAC | **PASS** | Native receipt trước actual stop; .026012/.053767s |
| Inference hang SAC / LiDAR loss PPO | **PASS** | .197447/.241749s và.289301/.360209s; dừng trước independent abort, recovery không auto-arm |
| Supervisor/bridge hang | **PASS** | Actual stops .311467/.336671s và.276607/.337303s trước primary E-stop |
| Supervisor/bridge abrupt death | **PASS containment** | SIGKILL qua pidfd, xác nhận death trước native expiry; actual stops .272211/.300252s và.312623/.327221s; không restart/auto-arm |
| Test/build/syntax/source freeze | **PASS** |430 pytest, hai ROS builds;67 application Python files compile; source hashes không đổi trong campaign |
| Individual historical304.510ms/318.592ms/rclpy causes | **UNRESOLVED** | Giữ nguyên lịch sử; không có contemporaneous evidence để gán root cause hồi tố |
| Full goal-navigation acceptance, longer pilot và Stage C benchmark/release | **NOT COMPLETED / NOT RUN trong campaign này** | Bounded smoke không phải goal completion; không có benchmark score mới |

Ngưỡng vẫn300ms watchdog,250ms heartbeat và.85s actual stopping, stopped-state dwell.20 simulation s. Nominal traces phải complete/dropped0 và cooperative shutdown. Trong bài SIGKILL có chủ đích, killed process không thể ghi terminal summary: chỉ công nhận **physical containment** nhờ kernel pidfd death event và native/sensor recorders độc lập; queued writer tail được ghi **UNOBSERVED**, không giả vờ có complete end-to-end trace.

ROS graph thực tế vẫn hiển thị GID supervisor cũ sau SIGKILL. Endpoint count/name không đủ chứng minh process còn sống hay cấp quyền arm; PID/start-time/boot và downstream state/freshness vẫn bắt buộc. Không process killed nào được khởi động lại để làm phép thử PASS.

## Bằng chứng hiện hành

- [22 yêu cầu được đối chiếu với artifact thực](../evidence/wsl_clock_rate_recovery_20261208/blocker_completion_audit.json).
- [Root analysis, các bản sửa và thất bại tooling được giữ](wsl_clock_rate_remediation.md).
- [10-run/motion/fault audit](../evidence/wsl_clock_rate_recovery_20261208/current_verification_summary_v2.json).
- [Hai SIGKILL runs và audit](../evidence/wsl_clock_rate_recovery_20261208/abrupt_termination/verified_outcomes.json).
- [Negative-yaw raw/direction audit](../evidence/wsl_clock_rate_recovery_20261208/negative_yaw_01/negative_direction_audit.json).

Phản biện ChatGPT là thông tin tham khảo; repository/raw data là nguồn chứng cứ. Quyền Gazebo do người dùng đã cấp vẫn áp dụng theo safety gate; ChatGPT không cấp hoặc thu hồi quyền. Không mở phần cứng, training, push/merge/main/Overleaf.

## Ranh giới đóng mục tiêu

Mục tiêu persistent **gỡ blocker tích hợp B1b bằng root evidence/sửa lỗi/safety qualification** đã đủ chứng cứ kỹ thuật trong cấu hình thử. Công việc dài hơn thuộc nhiệm vụ điều hướng/Stage C tiếp theo, không được dùng để kéo dài goal runtime này hoặc được đánh dấu đã xong nhờ smoke. Không có thay đổi production cho một pilot mode mới trong campaign này; nghiên cứu thiết kế pilot vẫn là kế hoạch chưa thực thi.

Đây không phải bảo đảm hard real-time cho mọi laptop load hoặc reboot. Sau boot/suspend/configuration change cần revalidate profile theo các kiểm tra đã có. Các failure lịch sử vẫn hữu ích cho nghiên cứu; chúng không tự được đổi thành PASS.

Git tại closure: `feat/gazebo-policy-adapter`, HEAD `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`; 20 tracked modified, 230 untracked status entries,0 staged. [Exact status](../evidence/wsl_clock_rate_recovery_20261208/completion_git_status.txt). Không commit/push/merge. Tất cả simulated control processes của campaign đã kết thúc; không dừng observer lịch sử.
