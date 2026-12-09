# Stage C3 — Phân tích kết quả giới hạn (2026-12-09)

## Trạng thái

**PARTIAL — chỉ có phân tích mô tả; chưa đủ dữ liệu để tối ưu hoặc kết luận so sánh thuật toán.** Không chạy huấn luyện, tuning hay thêm episode trong lượt này.

Phân tích dựa trên plan v9, SHA-256 `84a24f58deba38aad4b1605249fb3b58ddcaaf85920345b5b781aeed8227d483`, lịch held-out 900 entry, SHA-256 `87a43099129b6bb1af77d952c39088b3a5d6ea954c159ddf46c110977ea1e155`. Specification nghiệm thu chính thức vẫn `unverified`; đây là protocol làm việc đã được người dùng cho phép, không phải xác nhận nghiệm thu chính thức.

## Bằng chứng policy cùng scenario

PPO và SAC dùng cùng scenario `open-held_out_test-00-00`, cùng world SHA-256 `d8e78692f75ab931a0e9dbb41cd3465e1ace2e89f4de9424ff29f7bda703a1b4`, cùng goal và tiêu chí. Kết quả đã được validator kiểm tra và được plan v9 nhận từ các run trước.

| Phương pháp | Kết quả | Thời gian tới goal (sim s) | Độ dài đường (m) | SPL | Checkpoint SHA-256 |
|---|---:|---:|---:|---:|---|
| PPO | 1/1 success | 72.573 | 4.768755 | 0.914285 | `0c4f66119aa1ad32b08a89e192f206de455d395fc8a3a02cf201c4cb0ba420b5` |
| SAC | 1/1 success | 74.670 | 4.979496 | 0.875591 | `9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54` |

Trong đúng cặp quan sát đơn lẻ này, SAC lâu hơn 2.097 sim s và đi thêm 0.210741 m; SPL thấp hơn 0.038694. Mỗi phương pháp chỉ có một episode. Wilson 95% interval cho 1/1 success rất rộng `[0.2065, 1.0]`. Những số liệu này **không** chứng minh PPO tốt hơn SAC, không phải ước lượng success rate và không được dùng làm benchmark claim.

## Nav2 — attempt bị safety abort

Entry Nav2 cùng scenario chạy khoảng 100.9 sim s và không đạt goal:

- Goal distance tăng từ 4.252058 m lên 4.253376 m; trajectory ghi 0.002416 m path length và yaw đổi khoảng 0.70485 rad. Đây không phải goal-directed navigation success.
- `nav2_commands.csv`: 4,044 accepted, 4 deferred (`source_stamp_in_future`) và 1 rejected (`source_command_stale`).
- Các lệnh cuối mang cùng source stamp 100.588 s. Lệnh cuối tại simulation time 100.904 s là Twist zero, tuổi 316 ms, vượt giới hạn freshness 300 ms. Adapter từ chối lệnh; supervisor vào emergency stop. Đây là hành vi fail-closed đã quan sát được.
- Không có watchdog lease expiration trong kết quả runner; snapshot watchdog báo wheel targets bằng zero. Tuy vậy `exception_stop_observation.json` ghi `stop_latency_verified=false`; không được coi đây là PASS cho tiêu chí dừng 0.85 s.
- Nav2 container kết thúc với return code -11 khi cleanup; nguyên nhân chưa xác định. Run vẫn được giữ là thất bại, không được đổi thành success/timeout hay âm thầm bỏ khỏi lịch sử.
- `final_commands.csv` có 4,212 dòng; lệnh cuối linear/angular tối đa lần lượt 0.000486 m/s và 0.15 rad/s, trong caps của protocol. Điều đó không thay thế chứng cứ goal hoặc stop latency.
- Contact event file rỗng; không suy diễn điều đó thành chứng minh không va chạm trong một episode chưa hoàn tất.

Trace xác nhận adapter từ chối một lệnh có timestamp cũ, nhưng chưa xác định vì sao source timestamp không được cập nhật trong chuỗi output Nav2. Không thay đổi freshness limit, QoS, command semantics hay adapter để né lỗi.

## Tiến độ C2 và giới hạn C3

Plan v9 có 900 entry (300 scenario × 3 phương pháp): 2 policy result được nhận và một Nav2 attempt đã chạy nhưng safety-abort; 897 entry còn lại NOT RUN. Ba prelaunch failure từ các plan cũ được ghi là superseded trong provenance và vẫn được bảo toàn. Không chạy thêm method/scenario sau safety abort.

C3 optimization/tuning, held-out comparison có ý nghĩa thống kê, robustness analysis và kết luận về mục tiêu SR 80% đều **NOT RUN / chưa đủ dữ liệu**. Không có cơ sở để tối ưu checkpoint từ hai quan sát trên một open layout.

## Raw evidence

- PPO: `ai/evidence/stage_c_c2_benchmark_20261209_04/plan/attempts/001-ppo-open-held_out_test-00-00/` và receipt `adoption_validation_005_ppo/`.
- SAC: `ai/evidence/stage_c_c2_benchmark_20261209_07/plan/attempts/001-sac-open-held_out_test-00-00/` và receipt `adoption_validation_sac/`.
- Nav2: `ai/evidence/stage_c_c2_benchmark_20261209_09/plan/attempts/001-nav2-open-held_out_test-00-00/`.
- Ledger: `ai/evidence/stage_c_c2_benchmark_20261209_09/plan/attempts.jsonl`.
- Plan/schedule: `ai/evidence/stage_c_c2_benchmark_20261209_09/plan/benchmark_plan.json`.

Kết luận: có hai episode policy thành công đã được xác thực và một Nav2 safety abort. **C3 chỉ hoàn thành phần ghi nhận mô tả; chưa hoàn thành analysis/optimization work package.**
