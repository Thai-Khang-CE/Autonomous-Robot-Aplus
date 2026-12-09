# Pilot policy điều hướng Stage C — 2026-12-08

**Trạng thái hiện hành: dừng mở rộng motion sau FAIL `scan_stale` của SAC full validation.** Các pilot ngắn PASS không thay thế kiểm chứng ổn định cho episode dài và benchmark. B1b bounded-command/stop qualification vẫn là bằng chứng đúng trong phạm vi đã đo.

Các run dưới dùng cap 0,07 m/s và ±0,15 rad/s đã qualification độc lập, cùng supervisor/bridge/watchdog, arm tường minh, external abort 250 ms, watchdog 300 ms và stop 0,85 s. Goal thật ban đầu cách 3,5511 m. Pilot không tính vào held-out hoặc validation benchmark metrics.

| Run | Sim active đã ghi (s) | Goal distance cuối (m) | Stop Gazebo / odom (s) | Navigation |
|---|---:|---:|---|---|
| sac5_01 | 2.214 | 3.5442 | 0.0471 / 0.2184 | Chưa tới goal |
| ppo5_02 | 2.333 | 3.5427 | 0.0180 / 0.0625 | Chưa tới goal |
| sac15_02 | 7.248 | 3.3649 | 0.0139 / 0.1549 | Chưa tới goal |
| ppo15_02 | 7.273 | 3.3582 | 0.0287 / 0.1606 | Chưa tới goal |
| sac45_03 | 23.843 | 2.2318 | 0.0136 / 0.1538 | Chưa tới goal |
| ppo45_03 | 19.860 | 2.5102 | 0.0229 / 0.2099 | Chưa tới goal |

Các cửa sổ operator là 5/15/45 giây wall từ supervisor arm ACK, không reset deadline sau khi arm Gazebo. Runner dùng setter stop có sẵn trong 2,5 giây cuối (bound 3 giây giữ nguyên) và heartbeat abort xuyên suốt. Native timeout benchmark vẫn 120 giây mô phỏng. Outcome `pilot_window_elapsed` chỉ là kết thúc pilot, không phải thành công/timeout benchmark.

## FAIL được giữ nguyên

- `ppo5_01`: trước supervisor/arm, startup clock/odom/TF/watchdog quá tuổi 300 ms. Sửa startup wait có giới hạn: chỉ trước khi có final publisher, đúng boot/epoch/PID, trạng thái unarmed zero, không clock rewind/scan invalid; ghi mọi gap và bắt đầu lại toàn bộ 2 s freshness. Không thay freshness runtime hoặc tự re-arm.
- `ppo5_02`: runtime PASS, audit global-age cũ FAIL 323,568 ms. Audit offline mới xác minh mọi mẫu đó trước supervisor; sau supervisor max receipt age 24,0 ms. Raw FAIL và audit cũ giữ nguyên; file mới `independent_phase_aware_audit.json` phân biệt phase, không giảm ngưỡng 300 ms.
- `sac45_02`: clock profile screen FAIL trước Gazebo (ước lượng 1.297 ppm > 1.000 ppm). Đo QPC Windows mới 35 mẫu: sai lệch 42 ppm, cả uncertainty bounds <1.000 ppm. Không xác định cơ chế thay đổi tick thoáng qua; không tuyên bố sửa lâu dài. Zero-only và hai pilot 45 s sau đó có continuous clock samples, không vượt screen. Mọi FAIL vẫn giữ.
- `sacfull_03`: FAIL khi armed tại sim 29,861 s. `/scan` cuối sim 29,8 tới observer ở wall 41264,917284; mẫu kế sim 29,85 tới wall 41265,265411 (gap 348,127 ms). Observer Gazebo native cũng ghi gap 318,630 ms. Clock vẫn tiến và không rewind; native next-scan interval tương ứng 0,05 sim s / 0,31863 wall s. Độ chậm đã xuất hiện trước đường nhận `/scan` ROS, nhưng callback timestamp chưa tách được rendering, native publish hay scheduling. Không quy lỗi riêng bridge hoặc inference. Clock guard trong run này không lỗi (88–101 ppm).

Abort độc lập được watchdog nhận tại wall 41265,339339, wheel targets chốt zero. Snapshot odom gần zero. Chưa đủ xác minh dwell dừng chính thức từ snapshot lỗi này; không ghi PASS stop gate cho run FAIL. PPO full, Nav2 hiện hành và 900 held-out episodes **NOT RUN**. Không tự retry hoặc tiếp tục policy khác sau lỗi armed.

## Regression và provenance

Revision sau sửa startup: 561 pytest, failures=0, errors=0, skipped=0; hai ROS packages build PASS, py_compile/diff-check PASS.
Lệnh/exit codes và raw logs trong `ai/evidence/navigation_policy_pilots_20261208/regression/`. Raw CSV/JSONL, trace completion, clock monitor và FAILs cùng evidence root. Snapshot 503 source/config files và tracked patch ở `ai/evidence/stage_c_runtime_freeze_20261208/`; checkpoint gốc giữ nguyên.

Metadata timing được sửa theo code thực: policy worker 0,2 s (5 Hz) từ `environment.yaml`, supervisor riêng 0,05 s (20 Hz). Không đổi tần số chạy. Cap clipping 0,07/0,15 so với numerical 0,35/1,5 không phải uniform time scaling; ảnh hưởng curvature phải được phân tích trong kết quả.

Bước tiếp theo chỉ no-motion: đo WorldStatistics, sensor cadence và tài nguyên trong phiên dài, xác định cấu hình simulator đáp ứng freshness dưới tải. Không mở benchmark trước khi profile mới nếu có được qualification.
