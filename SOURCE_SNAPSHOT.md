# Robot Aplus — source checkpoint

Snapshot source ngày2026-12-09 trên feat/gazebo-policy-adapter. Đây là work in progress, không phải simulation release hoặc nghiệm thu StageC.

## Nội dung

Code/config/tests/docs của offline PPO/SAC integration, ROS2 supervisor, Gazebo watchdog, clock/epoch/owner verification, StageC protocol/scenarios/metrics/runner và các diagnostic harness viết trong quá trình làm. Historical source snapshots nằm dưới ai/evidence là bản phục vụ tái hiện/chẩn đoán, không phải runtime mặc định. Third_party giữ source input các dependency đã sửa (bridge/lifecycle), copyright/license headers được giữ.

Raw mới (CSV/JSONL/logs/results), checkpoints, environments, build/install outputs và core dump vẫn local. Không ghi đè hoặc xóa chúng. Raw đã tracked trong7 commit local trước snapshot vẫn được giữ trong lịch sử; không rewrite các commit đó.

## Trạng thái đã đo

- 824 pytest PASS; compileall và git diff --check exit0.
- robot_aplus_description +robot_aplus_simulation build PASS, exit0.
- Full-stack zero-only120simulation seconds với physics2ms validation candidate PASS sau correction phân loại status/native update; rawrun01FAIL giữ riêng, replay không đổi nhãn run.
- Native watchdog300ms wall và emergency-stop0.85s wall không đổi. New terminal command window đóng tại arm+119sim s; native hard timeout arm+120sim s, cần áp dụng thống nhất và freeze trước benchmark tiếp.
- Moving-stop/navigation trên physics2ms/terminal guard mới chưa chạy. RPP candidate chỉ là draft validation.
- C2 mới có các historical policy samples ghi trong báo cáo; chưa hoàn tất benchmark. C3 partial, C4 NO-GO. Historical304.510ms/318.592ms/rclpy root causes vẫn UNRESOLVED.

Đọc ai/docs/stage_c_current_completion_status.md, terminal_command_window_verification.md và stage_c_sensor_timing_profile_2026-12-09.md. Rebuild dependency overlays từ third_party phải đi kèm kiểm định loader/hash/zero-only/safety trên máy đích; không tắt guard để chạy.

Commit snapshot dùng author/committer nvviet05 <nvviet05@gmail.com>, không Co-authored-by. Push feature branch; main và Overleaf giữ nguyên.

Git whitespace check áp dụng bình thường cho runtime/tests/tài liệu hiện hành. Archived diagnostic source và third_party được miễn whitespace lint bằng .gitattributes để giữ nguyên byte/provenance; không thay đổi safety tests hoặc giới hạn.
